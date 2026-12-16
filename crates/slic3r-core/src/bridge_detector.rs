//! Port of libslic3r/BridgeDetector.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The bridge detector optimizes a direction of bridges over a region or a set
//! of regions. A bridge direction is considered optimal if the length of the
//! lines strung over the region is maximal. This is optimal if the bridge is
//! supported in a single direction only, but it may not likely be optimal if the
//! bridge region is supported from all sides; then an optimal solution would
//! find a direction with shortest bridges. The bridge orientation is measured
//! CCW from the X axis.
//!
//! # Ownership model
//!
//! Upstream holds `const ExPolygons &expolygons` aliasing either the caller's
//! vector or its own `expolygons_owned`, and `const ExPolygons &lower_slices`
//! aliasing the caller's. Here:
//!
//! * [`BridgeDetector::expolygons`] is **owned** (upstream's two constructors
//!   collapse into [`BridgeDetector::new`] taking one `ExPolygon` and
//!   [`BridgeDetector::new_multi`] taking `ExPolygons`; the
//!   `expolygons` / `expolygons_owned` aliasing pair has no Rust counterpart).
//! * `lower_slices` is borrowed as `&'a [ExPolygon]`, matching upstream's
//!   reference and avoiding a copy of the whole lower layer per bridge region.
//!
//! # Not ported
//!
//! * `BridgeDetector::operator=` — it exists only to suppress an MSVC warning.
//! * The `SLIC3R_DEBUG` `printf`s and the commented-out SVG dumps.
//! * `get_trapezoids` (the `boost::polygon` variant) — already commented out
//!   upstream.
//!
//! `compute_principal_components` lives in `PrincipalComponents2D.{hpp,cpp}`
//! upstream, which has no module of its own in this crate yet;
//! [`detect_bridging_direction`] needs it, so it is ported here as
//! [`compute_principal_components`] with its companion
//! [`compute_moments_of_area_of_triangle`]. Move them out when
//! `principal_components_2d` gets a module.

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    diff, diff_pl, expand, intersection, intersection_ex, intersection_ln, intersection_pl, offset,
    offset_ex, union_, union_safety_offset, ApplySafetyOffset,
};
use crate::expolygon::{
    expolygons_contain, get_extents_rotated_expolygons, to_lines_expolygons, to_polygons_expolygons,
    to_polylines, ExPolygon, ExPolygons,
};
use crate::geometry::directions_parallel;
use crate::libslic3r::{scaled_epsilon, unscale, CoordT, EPSILON, PI};
use crate::line::{Line, Lines};
use crate::multipoint::MultiPoint;
use crate::point::{cross2, Point, Points, Vec2d, Vec2f};
use crate::polygon::{
    polygons_append, polygons_rotate, to_points_polygons, to_polylines as polygons_to_polylines, Polygon,
    Polygons,
};
use crate::polyline::{to_lines_polylines, Polyline, Polylines};

/// `BridgeDetector::BridgeDirection`.
#[derive(Debug, Clone, Copy)]
struct BridgeDirection {
    angle: f64,
    coverage: f64,
    max_length: f64,
    /// Upstream spelling (`archored_percent`) kept so the field can be found by
    /// grepping the C++ source. It is computed but currently unused by the
    /// comparator; upstream's alternative comparator is commented out.
    archored_percent: f64,
}

impl BridgeDirection {
    fn new(angle: f64) -> Self {
        Self {
            angle,
            coverage: 0.,
            max_length: 0.,
            archored_percent: 0.,
        }
    }
}

/// `Slic3r::BridgeDetector`.
#[derive(Debug)]
pub struct BridgeDetector<'a> {
    /// The non-grown holes.
    pub expolygons: ExPolygons,
    /// Lower slices, all regions.
    pub lower_slices: &'a [ExPolygon],
    /// Scaled extrusion width of the infill.
    pub spacing: CoordT,
    /// Angle resolution for the brute force search of the best bridging angle.
    pub resolution: f64,
    /// The final optimal angle.
    pub angle: f64,

    /// Open lines representing the supporting edges.
    edges: Polylines,
    /// Closed polygons representing the supporting areas.
    anchor_regions: ExPolygons,
}

impl<'a> BridgeDetector<'a> {
    /// `BridgeDetector(ExPolygon, const ExPolygons&, coord_t)`.
    pub fn new(expolygon: ExPolygon, lower_slices: &'a [ExPolygon], spacing: CoordT) -> Self {
        Self::new_multi(vec![expolygon], lower_slices, spacing)
    }

    /// `BridgeDetector(const ExPolygons&, const ExPolygons&, coord_t)`.
    pub fn new_multi(expolygons: ExPolygons, lower_slices: &'a [ExPolygon], spacing: CoordT) -> Self {
        let mut this = Self {
            expolygons,
            lower_slices,
            spacing,
            resolution: 0.,
            angle: -1.,
            edges: Polylines::new(),
            anchor_regions: ExPolygons::new(),
        };
        this.initialize();
        this
    }

    /// `BridgeDetector::initialize()`.
    fn initialize(&mut self) {
        // 5 degrees stepping
        self.resolution = PI / 36.0;
        // output angle not known
        self.angle = -1.;

        // Outset our bridge by an arbitrary amount; we'll use this outer margin
        // for detecting anchors.
        let grown = offset(&self.expolygons[..], self.spacing as f32);

        // Detect possible anchoring edges of this bridging region. Detect what
        // edges lie on lower slices by turning bridge contour and holes into
        // polylines and then clipping them with each lower slice's contour.
        // Currently `edges` is only used to set a candidate direction of the
        // bridge (see `bridge_direction_candidates()`).
        let mut contours: Polygons = Vec::with_capacity(self.lower_slices.len());
        for expoly in self.lower_slices {
            contours.push(expoly.contour.clone());
        }
        self.edges = intersection_pl(&polygons_to_polylines(&grown)[..], &contours[..]);

        // Detect anchors as intersection between our bridge expolygon and the
        // lower slices. The safety offset is required to avoid Clipper from
        // detecting an empty intersection while Boost actually found some edges.
        self.anchor_regions = intersection_ex(
            &grown[..],
            &union_safety_offset(self.lower_slices)[..],
            ApplySafetyOffset::No,
        );
    }

    /// The supporting edges detected by `initialize()`
    /// (`BridgeDetector::_edges`).
    #[inline]
    pub fn edges(&self) -> &Polylines {
        &self.edges
    }

    /// The anchor regions detected by `initialize()`
    /// (`BridgeDetector::_anchor_regions`).
    #[inline]
    pub fn anchor_regions(&self) -> &ExPolygons {
        &self.anchor_regions
    }

    /// `BridgeDetector::detect_angle(double bridge_direction_override = 0.)`.
    ///
    /// If `bridge_direction_override != 0.`, that angle is used instead of
    /// auto-detect.
    pub fn detect_angle(&mut self, bridge_direction_override: f64) -> bool {
        if self.edges.is_empty() || self.anchor_regions.is_empty() {
            // The bridging region is completely in the air, there are no anchors
            // available at the layer below.
            return false;
        }

        let mut candidates: Vec<BridgeDirection> = Vec::new();
        if bridge_direction_override == 0. {
            let angles = self.bridge_direction_candidates();
            candidates.reserve(angles.len());
            for a in angles {
                candidates.push(BridgeDirection::new(a));
            }
        } else {
            candidates.push(BridgeDirection::new(bridge_direction_override));
        }

        // Outset the bridge expolygon by half the amount we used for detecting
        // anchors; we'll use this one to clip our test lines and be sure that
        // their endpoints are inside the anchors and not on their contours
        // leading to false negatives.
        let clip_area = offset(&self.expolygons[..], 0.5 * self.spacing as f32);

        // We'll now try several directions using a rudimentary visibility check:
        // bridge in several directions and then sum the length of lines having
        // both endpoints within anchors.
        let mut have_coverage = false;
        #[allow(clippy::needless_range_loop)] // indexed to mirror upstream's `candidates[i_angle]` writes
        for i_angle in 0..candidates.len() {
            let angle = candidates[i_angle].angle;

            let lines = {
                // Get an oriented bounding box around the anchor regions.
                let bbox: BoundingBox = get_extents_rotated_expolygons(&self.anchor_regions, -angle);
                // Cover the region with line segments.
                let mut lines: Lines = Vec::with_capacity(
                    ((bbox.max.y - bbox.min.y + self.spacing) / self.spacing).max(0) as usize,
                );
                let s = angle.sin();
                let c = angle.cos();
                // FIXME Vojtech: The lines shall be spaced half the line width
                // from the edge, but then some of the test cases fail. Need to
                // adjust the test cases then?
                //   for y in (bbox.min.y + self.spacing / 2 ..= bbox.max.y)
                let mut y = bbox.min.y;
                while y <= bbox.max.y {
                    lines.push(Line::new(
                        Point::new(
                            (c * bbox.min.x as f64 - s * y as f64).round() as CoordT,
                            (c * y as f64 + s * bbox.min.x as f64).round() as CoordT,
                        ),
                        Point::new(
                            (c * bbox.max.x as f64 - s * y as f64).round() as CoordT,
                            (c * y as f64 + s * bbox.max.x as f64).round() as CoordT,
                        ),
                    ));
                    y += self.spacing;
                }
                lines
            };

            let mut total_length = 0.;
            let mut max_length: f64 = 0.;
            {
                let clipped_lines = intersection_ln(&lines, &clip_area);
                let mut archored_line_num = 0usize;
                for line in &clipped_lines {
                    if expolygons_contain(&self.anchor_regions, line.a, true)
                        && expolygons_contain(&self.anchor_regions, line.b, true)
                    {
                        // This line could be anchored.
                        let len = line.length();
                        total_length += len;
                        max_length = max_length.max(len);
                        archored_line_num += 1;
                    }
                }
                if !clipped_lines.is_empty() && archored_line_num > 0 {
                    candidates[i_angle].archored_percent =
                        archored_line_num as f64 / clipped_lines.len() as f64;
                }
            }
            if total_length == 0. {
                continue;
            }

            have_coverage = true;
            // Sum length of bridged lines.
            candidates[i_angle].coverage = total_length;
            // The following produces more correct results in some cases and more
            // broken in others. TODO: investigate, as it looks more reliable than
            // line clipping:
            //   coverage = sum of the areas of self.coverage(angle)
            // max length of bridged lines
            candidates[i_angle].max_length = max_length;
        }

        // If no direction produced coverage, then there's no bridge direction.
        if !have_coverage {
            return false;
        }

        // Sort directions by coverage - most coverage first.
        //
        // Upstream quirk: `std::sort` with `operator<` defined as
        // `this->coverage > other.coverage` is an *unstable* descending sort, so
        // upstream's relative order of equal-coverage candidates is unspecified.
        // A stable sort is used here so the port is deterministic; see the test
        // `equal_coverage_candidates_keep_their_relative_order`.
        candidates.sort_by(|a, b| {
            b.coverage
                .partial_cmp(&a.coverage)
                .unwrap_or(std::cmp::Ordering::Equal)
        });

        // If any other direction is within extrusion width of coverage, prefer it
        // if shorter.
        // TODO: There are two options here - within width of the angle with most
        // coverage, or within width of the currently preferred?
        let mut i_best = 0usize;
        let mut i = 1usize;
        while i < candidates.len()
            && candidates[i_best].coverage - candidates[i].coverage < self.spacing as f64
        {
            if candidates[i].max_length < candidates[i_best].max_length {
                i_best = i;
            }
            i += 1;
        }

        self.angle = candidates[i_best].angle;
        if self.angle >= PI {
            self.angle -= PI;
        }

        true
    }

    /// `BridgeDetector::bridge_direction_candidates()`.
    fn bridge_direction_candidates(&self) -> Vec<f64> {
        // We test angles according to the configured resolution.
        let mut angles: Vec<f64> = Vec::new();
        // Upstream: `for (int i = 0; i <= PI/this->resolution; ++i)`. The bound is
        // recomputed (as a double comparison against an int) on every iteration.
        let n = (PI / self.resolution).floor() as i64;
        for i in 0..=n {
            angles.push(i as f64 * self.resolution);
        }

        // We also test angles of each bridge contour.
        {
            let lines = to_lines_expolygons(&self.expolygons);
            for line in &lines {
                angles.push(line.direction());
            }
        }

        // We also test angles of each open supporting edge (this finds the
        // optimal angle for C-shaped supports).
        for edge in &self.edges {
            if edge.first_point() != edge.last_point() {
                angles.push(Line::new(*edge.first_point(), *edge.last_point()).direction());
            }
        }

        // Remove duplicates.
        let min_resolution = PI / 180.0; // 1 degree
        angles.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let mut i = 1usize;
        while i < angles.len() {
            if directions_parallel(angles[i], angles[i - 1], min_resolution) {
                angles.remove(i);
            } else {
                i += 1;
            }
        }
        // Compare the first value with the last one and remove the greatest one
        // (PI) in case they are parallel (PI, 0).
        if !angles.is_empty() && directions_parallel(angles[0], angles[angles.len() - 1], min_resolution) {
            angles.pop();
        }

        angles
    }

    /// `BridgeDetector::coverage(double angle = -1, bool precise = true)`.
    ///
    /// Pass `angle = -1.` to use the angle found by
    /// [`BridgeDetector::detect_angle`].
    pub fn coverage(&self, angle: f64, precise: bool) -> Polygons {
        let angle = if angle == -1. { self.angle } else { angle };

        let mut covered: Polygons = Vec::new();

        if angle != -1. {
            // Get anchors, convert them to Polygons and rotate them.
            let mut anchors = to_polygons_expolygons(&self.anchor_regions);
            polygons_rotate(&mut anchors, PI / 2.0 - angle);

            for expolygon in &self.expolygons {
                // Clone our expolygon and rotate it so that we work with vertical
                // lines.
                let mut expolygon = expolygon.clone();
                expolygon.rotate(PI / 2.0 - angle);
                // Outset the bridge expolygon by half the amount we used for
                // detecting anchors; we'll use this one to generate our
                // trapezoids and be sure that their vertices are inside the
                // anchors and not on their contours leading to false negatives.
                for expoly in offset_ex(&expolygon, 0.5 * self.spacing as f32) {
                    // Compute trapezoids according to a vertical orientation.
                    let mut trapezoids: Polygons = Vec::new();
                    if !precise {
                        get_trapezoids2_rotated(&expoly, &mut trapezoids, PI / 2.);
                    } else {
                        get_trapezoids3_half(&expoly, &mut trapezoids, self.spacing as f32);
                    }
                    for mut trapezoid in trapezoids {
                        let n_supported;
                        if !precise {
                            // Not nice, we need a more robust non-numeric check.
                            // Improvement 1: take into account when we go into
                            // the supported area.
                            let mut n = 0usize;
                            for supported_line in intersection_ln(&trapezoid.lines(), &anchors) {
                                if supported_line.length() >= self.spacing as f64 {
                                    n += 1;
                                }
                            }
                            n_supported = n;
                        } else {
                            let intersects =
                                intersection(&[trapezoid.clone()][..], &anchors[..], ApplySafetyOffset::No);
                            n_supported = intersects.len();

                            if n_supported >= 2 {
                                // Trim it to not allow it to go outside of the
                                // intersections.
                                let mut center_bound = intersects[0].bounding_box();
                                let mut min_y = center_bound.center().y;
                                let mut max_y = center_bound.center().y;
                                for poly_bound in &intersects {
                                    center_bound = poly_bound.bounding_box();
                                    if min_y > center_bound.center().y {
                                        min_y = center_bound.center().y;
                                    }
                                    if max_y < center_bound.center().y {
                                        max_y = center_bound.center().y;
                                    }
                                }
                                let mut min_x = trapezoid.points[0].x;
                                let mut max_x = trapezoid.points[0].x;
                                for p in &trapezoid.points {
                                    if min_x > p.x {
                                        min_x = p.x;
                                    }
                                    if max_x < p.x {
                                        max_x = p.x;
                                    }
                                }
                                // Add what `get_trapezoids3_half` has removed
                                // (+EPSILON).
                                min_x -= self.spacing / 4 + 1;
                                max_x += self.spacing / 4 + 1;
                                let mid_x = (min_x + max_x) / 2;
                                for p in &mut trapezoid.points {
                                    if p.y < min_y {
                                        p.y = min_y;
                                    }
                                    if p.y > max_y {
                                        p.y = max_y;
                                    }
                                    if p.x > min_x && p.x < mid_x {
                                        p.x = min_x;
                                    }
                                    if p.x < max_x && p.x > mid_x {
                                        p.x = max_x;
                                    }
                                }
                            }
                        }

                        if n_supported >= 2 {
                            covered.push(trapezoid);
                        }
                    }
                }
            }

            // Unite the trapezoids before rotation, as the rotation creates tiny
            // gaps and intersections between the trapezoids instead of exact
            // overlaps.
            covered = union_(&covered[..]);
            // Intersect trapezoids with the actual bridge area to remove extra
            // margins and append it to the result.
            polygons_rotate(&mut covered, -(PI / 2.0 - angle));
        }
        covered
    }

    /// `BridgeDetector::unsupported_edges(double angle, Polylines *unsupported)`.
    ///
    /// Returns the bridge edges (as polylines) that are not supported but would
    /// allow the entire bridge area to be bridged with the detected angle if
    /// supported too.
    pub fn unsupported_edges_into(&self, angle: f64, unsupported: &mut Polylines) {
        let angle = if angle == -1. { self.angle } else { angle };
        if angle == -1. {
            return;
        }

        let grown_lower = offset(self.lower_slices, self.spacing as f32);

        for it_expoly in &self.expolygons {
            // Get unsupported bridge edges (both contour and holes).
            let unsupported_lines =
                to_lines_polylines(&diff_pl(&to_polylines(it_expoly)[..], &grown_lower[..]));
            // Split into individual segments and filter out edges parallel to the
            // bridging angle.
            // TODO: angle tolerance should probably be based on segment length and
            // flow width, so that we build supports whenever there's a chance that
            // at least one or two bridge extrusions would be anchored within such
            // length (i.e. a slightly non-parallel bridging direction might still
            // benefit from anchors if long enough):
            //   let angle_tolerance = PI / 180.0 * 5.0;
            for line in &unsupported_lines {
                if !directions_parallel(line.direction(), angle, 0.0) {
                    unsupported.push(Polyline::from_points(vec![line.a, line.b]));
                }
            }
        }
    }

    /// `BridgeDetector::unsupported_edges(double angle = -1)`.
    pub fn unsupported_edges(&self, angle: f64) -> Polylines {
        let mut pp = Polylines::new();
        self.unsupported_edges_into(angle, &mut pp);
        pp
    }
}

/// `static void get_trapezoids2(const ExPolygon&, Polygons*)`.
///
/// This algorithm may return more trapezoids than necessary (i.e. it may break a
/// single trapezoid into several because other parts of the object have x
/// coordinates in the middle).
fn get_trapezoids2(expoly: &ExPolygon, polygons: &mut Polygons) {
    let src_polygons = crate::expolygon::to_polygons(expoly);
    // Get all points of this ExPolygon.
    let pp: Points = to_points_polygons(&src_polygons);
    if pp.is_empty() {
        return;
    }

    // Build our bounding box.
    let bb = BoundingBox::from_points(&pp);

    // Get all x coordinates.
    let mut xx: Vec<CoordT> = Vec::with_capacity(pp.len());
    for p in &pp {
        xx.push(p.x);
    }
    xx.sort_unstable();

    // Find trapezoids by looping from first to next-to-last coordinate.
    let mut rectangle = [Polygon::new()];
    for i in 0..xx.len() - 1 {
        let x = xx[i];
        let next_x = xx[i + 1];
        if x != next_x {
            // Intersect with rectangle, append results to the return value.
            rectangle[0] = Polygon::from_points(vec![
                Point::new(x, bb.min.y),
                Point::new(next_x, bb.min.y),
                Point::new(next_x, bb.max.y),
                Point::new(x, bb.max.y),
            ]);
            polygons_append(
                polygons,
                &intersection(&rectangle[..], &src_polygons[..], ApplySafetyOffset::No),
            );
        }
    }
}

/// `static void get_trapezoids2(const ExPolygon&, Polygons*, double angle)`.
fn get_trapezoids2_rotated(expoly: &ExPolygon, polygons: &mut Polygons, angle: f64) {
    let mut clone = expoly.clone();
    clone.rotate(PI / 2. - angle);
    get_trapezoids2(&clone, polygons);
    for polygon in polygons.iter_mut() {
        polygon.rotate(-(PI / 2. - angle));
    }
}

/// `void get_trapezoids3_half(const ExPolygon&, Polygons*, float spacing)`.
pub fn get_trapezoids3_half(expoly: &ExPolygon, polygons: &mut Polygons, spacing: f32) {
    // Get all points of this ExPolygon.
    let pp: Points = crate::expolygon::to_points(expoly);

    if pp.is_empty() {
        return;
    }

    // Build our bounding box.
    let bb = BoundingBox::from_points(&pp);

    // Get all x coordinates.
    let mut min_x = pp[0].x;
    let mut max_x = pp[0].x;
    for p in &pp {
        if min_x > p.x {
            min_x = p.x;
        }
        if max_x < p.x {
            max_x = p.x;
        }
    }
    let mut xx: Vec<CoordT> = Vec::new();
    // Upstream quirk: the loop increments by `(coord_t)spacing`. A spacing that
    // truncates to zero would loop forever in C++; guard it here.
    let step = spacing as CoordT;
    if step > 0 {
        let mut x = min_x;
        while x < max_x - (spacing / 2.) as CoordT {
            xx.push(x);
            x += step;
        }
    }
    xx.push(max_x);

    // Find trapezoids by looping from first to next-to-last coordinate.
    let src_polygons = crate::expolygon::to_polygons(expoly);
    for i in 0..xx.len() - 1 {
        let x = xx[i];
        let next_x = xx[i + 1];
        if x == next_x {
            continue;
        }

        // Build rectangle.
        let poly = Polygon::from_points(vec![
            Point::new(x + step / 4, bb.min.y),
            Point::new(next_x - step / 4, bb.min.y),
            Point::new(next_x - step / 4, bb.max.y),
            Point::new(x + step / 4, bb.max.y),
        ]);

        // Intersect with this expolygon, append results to the return value.
        polygons_append(
            polygons,
            &intersection(&[poly][..], &src_polygons[..], ApplySafetyOffset::No),
        );
    }
}

// ---------------------------------------------------------------------------
// Free functions from BridgeDetector.hpp
// ---------------------------------------------------------------------------

/// `detect_bridging_direction(const Lines &floating_edges, const Polygons &overhang_area)`.
///
/// Returns the ideal bridge direction and the unsupported bridge endpoints
/// distance.
///
/// Upstream collects the candidate directions in a `std::unordered_map<double,
/// Vec2d>`, whose iteration order is unspecified; the minimum-cost search uses a
/// strict `<`, so on an exact cost tie upstream's winner depends on that order.
/// This port keeps insertion order (first line wins a duplicate quantized angle,
/// matching `emplace`) so the result is deterministic.
pub fn detect_bridging_direction(floating_edges: &[Line], overhang_area: &[Polygon]) -> (Vec2d, f64) {
    if floating_edges.is_empty() {
        // Consider this area anchored from all sides, pick a bridging direction
        // that will likely yield the shortest bridges.
        let (_pc1, pc2) = compute_principal_components(overhang_area);
        if pc2 == Vec2f::zero() {
            // The overhang may be smaller than the resolution. In this case, any
            // direction is ok.
            return (Vec2d::new(1.0, 0.0), 0.0);
        } else {
            return (pc2.normalized().cast::<f64>(), 0.0);
        }
    }

    // The overhang is not fully surrounded by anchors; in that case, find such a
    // direction that will minimize the number of bridge ends / 180 turns in the
    // air.
    let mut keys: Vec<i64> = Vec::new();
    let mut directions: Vec<Vec2d> = Vec::new();
    for l in floating_edges {
        let normal = l.normal().to_vec2d().normalized();
        let quantized_angle = (normal.y.atan2(normal.x) * 1000.0).ceil();
        let key = quantized_angle as i64;
        if !keys.contains(&key) {
            keys.push(key);
            directions.push(normal);
        }
    }
    // It is actually the cost of a perpendicular bridge direction - we find the
    // minimal cost and then return the perpendicular direction.
    let mut direction_costs: Vec<(Vec2d, f64)> = directions.into_iter().map(|d| (d, 0.0)).collect();

    for l in floating_edges {
        let line = (l.b - l.a).to_vec2d();
        for dir_cost in direction_costs.iter_mut() {
            // The dot product already contains the length of the line;
            // `dir_cost.0` is normalized.
            dir_cost.1 += line.dot(dir_cost.0).abs();
        }
    }

    let mut result_dir = Vec2d::new(1.0, 1.0);
    let mut min_cost = f64::MAX;
    for cost in &direction_costs {
        if cost.1 < min_cost {
            // Now flip the orientation back and return the direction of the
            // bridge extrusions.
            result_dir = Vec2d::new(cost.0.y, -cost.0.x);
            min_cost = cost.1;
        }
    }

    (result_dir, min_cost)
}

/// `detect_bridging_direction(const Polygons &to_cover, const Polygons &anchors_area)`.
pub fn detect_bridging_direction_polygons(to_cover: &[Polygon], anchors_area: &[Polygon]) -> (Vec2d, f64) {
    let overhang_area = diff(to_cover, anchors_area, ApplySafetyOffset::No);
    let floating_edges: Lines = to_lines_polylines(&diff_pl(
        &polygons_to_polylines(&overhang_area)[..],
        &expand(anchors_area, scaled_epsilon() as f32)[..],
    ));
    detect_bridging_direction(&floating_edges, &overhang_area)
}

// ---------------------------------------------------------------------------
// PrincipalComponents2D.{hpp,cpp} — see the module doc comment.
// ---------------------------------------------------------------------------

/// `compute_moments_of_area_of_triangle(const Vec2f&, const Vec2f&, const Vec2f&)`.
///
/// Returns `(triangle area, first_moment_of_area_xy, second_moment_of_area_xy,
/// second_moment_of_area_covariance)`. None of the values is divided/normalized
/// by area. The function computes an integral over the area of the triangle with
/// `f(x,y) = x` for the first moments of area (`y` is analogous),
/// `f(x,y) = x^2` for the second moment of area and `f(x,y) = x*y` for the
/// second moment of area covariance.
pub fn compute_moments_of_area_of_triangle(a: Vec2f, b: Vec2f, c: Vec2f) -> (f32, Vec2f, Vec2f, f32) {
    let jacobian_determinant_abs = ((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y)).abs();

    let second_moment_of_area_xy = (a.cwise_product(a)
        + b.cwise_product(b)
        + b.cwise_product(c)
        + c.cwise_product(c)
        + a.cwise_product(b + c))
        * jacobian_determinant_abs
        / 12.0f32;

    let second_moment_of_area_covariance = jacobian_determinant_abs
        * (1.0f32 / 24.0f32)
        * (a.y * (b.x + c.x)
            + a.x * (2.0 * a.y + b.y + c.y)
            + b.y * c.x
            + b.x * c.y
            + 2.0 * b.x * b.y
            + 2.0 * c.x * c.y);

    let area = jacobian_determinant_abs * 0.5;

    let first_moment_of_area_xy = (a + b + c) * jacobian_determinant_abs / 6.0f32;

    (
        area,
        first_moment_of_area_xy,
        second_moment_of_area_xy,
        second_moment_of_area_covariance,
    )
}

/// `compute_principal_components(const Polygons &polys)`.
///
/// Returns two eigenvectors of the area covered by the given polygons, sorted by
/// their corresponding eigenvalue, largest first.
pub fn compute_principal_components(polys: &[Polygon]) -> (Vec2f, Vec2f) {
    let mut centroid_accumulator = Vec2f::zero();
    let mut second_moment_of_area_accumulator = Vec2f::zero();
    let mut second_moment_of_area_covariance_accumulator = 0.0f32;
    let mut area = 0.0f32;

    for poly in polys {
        if poly.points.is_empty() {
            continue;
        }
        let p0 = unscaled_vec2f(*poly.first_point());
        for i in 2..poly.points.len() {
            let p1 = unscaled_vec2f(poly.points[i - 1]);
            let p2 = unscaled_vec2f(poly.points[i]);

            let sign = if cross2(p1 - p0, p2 - p1) > 0.0 {
                1.0f32
            } else {
                -1.0f32
            };

            let (triangle_area, first_moment_of_area, second_moment_area, second_moment_of_area_covariance) =
                compute_moments_of_area_of_triangle(p0, p1, p2);
            area += sign * triangle_area;
            centroid_accumulator += first_moment_of_area * sign;
            second_moment_of_area_accumulator += second_moment_area * sign;
            second_moment_of_area_covariance_accumulator += sign * second_moment_of_area_covariance;
        }
    }

    if area <= 0.0 {
        return (Vec2f::zero(), Vec2f::zero());
    }

    let centroid = centroid_accumulator / area;
    let variance = second_moment_of_area_accumulator / area - centroid.cwise_product(centroid);
    let covariance = (second_moment_of_area_covariance_accumulator / area - centroid.x * centroid.y) as f64;

    if covariance.abs() < EPSILON {
        let result = (Vec2f::new(variance.x, 0.0), Vec2f::new(0.0, variance.y));
        if variance.y > variance.x {
            return (result.1, result.0);
        } else {
            return result;
        }
    }
    let covariance = covariance as f32;

    // Now we find the first principal component of the covered area by computing
    // the max eigenvalue and the corresponding eigenvector of the covariance
    // matrix. The covariance matrix C is
    //     | VarX  Cov  |
    //     | Cov   VarY |
    // Eigenvalues are solutions to det(C - lI) = 0, where l is the eigenvalue and
    // I the unit matrix. The eigenvector for eigenvalue l is any vector v such
    // that Cv = lv.
    let disc = ((variance.x - variance.y) * (variance.x - variance.y) + 4.0 * covariance * covariance).sqrt();
    let eigenvalue_a = 0.5 * (variance.x + variance.y + disc);
    let eigenvalue_b = 0.5 * (variance.x + variance.y - disc);
    let eigenvector_a = Vec2f::new((eigenvalue_a - variance.y) / covariance, 1.0);
    let eigenvector_b = Vec2f::new((eigenvalue_b - variance.y) / covariance, 1.0);

    (eigenvector_a, eigenvector_b)
}

/// `unscaled(const Point&).cast<float>()`.
#[inline]
fn unscaled_vec2f(p: Point) -> Vec2f {
    Vec2f::new(unscale(p.x) as f32, unscale(p.y) as f32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;

    fn square(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::from_points(vec![
            Point::new(scaled(x0), scaled(y0)),
            Point::new(scaled(x1), scaled(y0)),
            Point::new(scaled(x1), scaled(y1)),
            Point::new(scaled(x0), scaled(y1)),
        ])
    }

    fn ex(p: Polygon) -> ExPolygon {
        ExPolygon::from_contour(p)
    }

    /// A bridge fully in the air has neither edges nor anchors, so
    /// `detect_angle()` must fail.
    #[test]
    fn bridge_in_the_air_has_no_angle() {
        let bridge = ex(square(0., 0., 10., 10.));
        let lower: ExPolygons = Vec::new();
        let mut bd = BridgeDetector::new(bridge, &lower, scaled(0.5));
        assert!(!bd.detect_angle(0.));
        assert_eq!(bd.angle, -1.);
        assert!(bd.coverage(-1., true).is_empty());
        assert!(bd.unsupported_edges(-1.).is_empty());
    }

    /// A rectangular bridge anchored on its two short (left/right) sides must
    /// bridge across X, i.e. at angle 0 (upstream measures CCW from the X axis).
    #[test]
    fn bridge_anchored_on_two_sides_bridges_across_the_gap() {
        // Bridge spans x in [0, 20], y in [0, 6].
        let bridge = ex(square(0., 0., 20., 6.));
        // Anchors at x in [-4, 0] and [20, 24] over the full y range.
        let lower: ExPolygons = vec![ex(square(-4., -1., 0.5, 7.)), ex(square(19.5, -1., 24., 7.))];
        let mut bd = BridgeDetector::new(bridge, &lower, scaled(0.5));
        assert!(bd.detect_angle(0.));
        // Angle 0 == bridging along X.
        assert!(
            bd.angle.abs() < PI / 36.0 || (bd.angle - PI).abs() < PI / 36.0,
            "angle {} is not along X",
            bd.angle
        );
        let covered = bd.coverage(-1., true);
        assert!(!covered.is_empty());
        let covered_area: f64 = covered.iter().map(|p| p.area()).sum();
        // The covered area must be a sizeable fraction of the bridge area.
        assert!(
            covered_area > 0.5 * scaled(20.) as f64 * scaled(6.) as f64,
            "covered area {} too small",
            covered_area
        );
    }

    /// `detect_angle(override)` short-circuits the sweep and uses the given
    /// angle verbatim (modulo the `>= PI` fold).
    #[test]
    fn detect_angle_honours_the_override() {
        let bridge = ex(square(0., 0., 20., 6.));
        let lower: ExPolygons = vec![ex(square(-4., -1., 0.5, 7.)), ex(square(19.5, -1., 24., 7.))];
        let mut bd = BridgeDetector::new(bridge, &lower, scaled(0.5));
        assert!(bd.detect_angle(PI / 2.));
        assert!((bd.angle - PI / 2.).abs() < 1e-12);
    }

    /// Upstream folds an angle of PI or more back into `[0, PI)`.
    #[test]
    fn detect_angle_folds_angles_at_or_above_pi() {
        let bridge = ex(square(0., 0., 20., 6.));
        let lower: ExPolygons = vec![ex(square(-4., -1., 0.5, 7.)), ex(square(19.5, -1., 24., 7.))];
        let mut bd = BridgeDetector::new(bridge, &lower, scaled(0.5));
        // 1.2 * PI >= PI, so it must come back as 0.2 * PI.
        assert!(bd.detect_angle(1.2 * PI));
        assert!((bd.angle - 0.2 * PI).abs() < 1e-9, "angle {}", bd.angle);
    }

    /// The candidate sweep starts at 0 and steps by the 5 degree resolution, and
    /// the last candidate (PI) is dropped because it is parallel to the first.
    #[test]
    fn direction_candidates_cover_the_half_circle_without_duplicates() {
        let bridge = ex(square(0., 0., 20., 6.));
        let lower: ExPolygons = vec![ex(square(-4., -1., 0.5, 7.))];
        let bd = BridgeDetector::new(bridge, &lower, scaled(0.5));
        let angles = bd.bridge_direction_candidates();
        assert!(!angles.is_empty());
        // Sorted ascending.
        assert!(angles.windows(2).all(|w| w[0] <= w[1]));
        // In [0, PI): PI itself is popped as parallel to 0.
        assert!(angles[0] >= 0.);
        assert!(*angles.last().unwrap() < PI);
        // No two neighbours within 1 degree of each other.
        assert!(angles
            .windows(2)
            .all(|w| !directions_parallel(w[1], w[0], PI / 180.0)));
    }

    /// Equal-coverage candidates keep the order they were generated in. Upstream
    /// uses `std::sort` (unstable), which leaves that order unspecified; this
    /// port pins it.
    #[test]
    fn equal_coverage_candidates_keep_their_relative_order() {
        let mut v = [
            BridgeDirection::new(0.1),
            BridgeDirection::new(0.2),
            BridgeDirection::new(0.3),
        ];
        for d in v.iter_mut() {
            d.coverage = 1.0;
        }
        v.sort_by(|a, b| b.coverage.partial_cmp(&a.coverage).unwrap());
        assert_eq!(v[0].angle, 0.1);
        assert_eq!(v[1].angle, 0.2);
        assert_eq!(v[2].angle, 0.3);
    }

    /// An unsupported (free-hanging) edge perpendicular to the bridging
    /// direction is reported; the anchored ones are not.
    #[test]
    fn unsupported_edges_reports_the_free_hanging_sides() {
        let bridge = ex(square(0., 0., 20., 6.));
        let lower: ExPolygons = vec![ex(square(-4., -1., 0.5, 7.)), ex(square(19.5, -1., 24., 7.))];
        let bd = BridgeDetector::new(bridge, &lower, scaled(0.5));
        // Bridging along X: the long y = 0 and y = 6 edges run parallel to the
        // bridge and are filtered out, so nothing perpendicular remains free.
        let unsupported = bd.unsupported_edges(0.);
        for pl in &unsupported {
            assert_eq!(pl.points.len(), 2);
        }
        // Bridging along Y instead: the long free edges are now perpendicular to
        // the bridging direction and must be reported.
        let unsupported_y = bd.unsupported_edges(PI / 2.);
        assert!(!unsupported_y.is_empty());
    }

    /// `coverage(-1., _)` with no detected angle returns nothing.
    #[test]
    fn coverage_without_an_angle_is_empty() {
        let bridge = ex(square(0., 0., 20., 6.));
        let lower: ExPolygons = vec![ex(square(-4., -1., 0.5, 7.))];
        let bd = BridgeDetector::new(bridge, &lower, scaled(0.5));
        assert_eq!(bd.angle, -1.);
        assert!(bd.coverage(-1., true).is_empty());
    }

    /// Both the precise and the imprecise trapezoid decompositions cover a
    /// well-anchored bridge.
    #[test]
    fn coverage_precise_and_imprecise_both_cover() {
        let bridge = ex(square(0., 0., 20., 6.));
        let lower: ExPolygons = vec![ex(square(-4., -1., 0.5, 7.)), ex(square(19.5, -1., 24., 7.))];
        let mut bd = BridgeDetector::new(bridge, &lower, scaled(0.5));
        assert!(bd.detect_angle(0.));
        let precise: f64 = bd.coverage(-1., true).iter().map(|p| p.area()).sum();
        let imprecise: f64 = bd.coverage(-1., false).iter().map(|p| p.area()).sum();
        assert!(precise > 0.);
        assert!(imprecise > 0.);
    }

    /// The multi-expolygon constructor sees both islands.
    #[test]
    fn new_multi_detects_anchors_of_every_island() {
        let bridges = vec![ex(square(0., 0., 20., 6.)), ex(square(0., 20., 20., 26.))];
        let lower: ExPolygons = vec![
            ex(square(-4., -1., 0.5, 7.)),
            ex(square(19.5, -1., 24., 7.)),
            ex(square(-4., 19., 0.5, 27.)),
            ex(square(19.5, 19., 24., 27.)),
        ];
        let mut bd = BridgeDetector::new_multi(bridges, &lower, scaled(0.5));
        assert!(!bd.anchor_regions().is_empty());
        assert!(bd.detect_angle(0.));
    }

    /// `compute_principal_components` on an axis-aligned rectangle: the largest
    /// eigenvector is along the long axis.
    #[test]
    fn principal_components_of_a_rectangle_follow_its_long_axis() {
        let polys = vec![square(0., 0., 20., 2.)];
        let (pc1, pc2) = compute_principal_components(&polys);
        // Covariance is ~0 for an axis-aligned rectangle centred on the axes, so
        // upstream takes the degenerate branch and returns axis vectors.
        assert!(pc1.x.abs() > pc1.y.abs(), "pc1 = {:?}", pc1);
        assert!(pc2.y.abs() >= pc2.x.abs(), "pc2 = {:?}", pc2);
    }

    /// A fully enclosed overhang (no floating edges) falls back to the principal
    /// components branch.
    #[test]
    fn detect_bridging_direction_without_floating_edges() {
        let overhang = vec![square(0., 0., 20., 2.)];
        let (dir, cost) = detect_bridging_direction(&[], &overhang);
        assert_eq!(cost, 0.0);
        assert!(dir.norm() > 0.);
    }

    /// The `Polygons` overload finds the direction minimizing the number of
    /// bridge ends over the uncovered part.
    #[test]
    fn detect_bridging_direction_polygons_runs_end_to_end() {
        let to_cover = vec![square(0., 0., 20., 6.)];
        let anchors = vec![square(-4., -1., 0.5, 7.), square(19.5, -1., 24., 7.)];
        let (dir, cost) = detect_bridging_direction_polygons(&to_cover, &anchors);
        assert!(dir.norm() > 0.);
        assert!(cost >= 0.);
    }
}

// ---------------------------------------------------------------------------
// End to end against the accuracy fixture
// ---------------------------------------------------------------------------

/// `M3_bridge_pillars.stl` is two 10 x 10 mm pillars at X 0..10 and X 40..50,
/// both 30 mm tall, capped by a 50 x 10 x 5 mm slab from Z 25 to Z 30. The slab's
/// underside is a 30 mm bridge whose only anchors are the two pillar tops, so the
/// bridge lines must run **along X**, from one pillar to the other. A bridge run
/// along Y would be 10 mm long, anchored at neither end, and would fall.
///
/// These tests exist because the coverage diff reported [`BridgeDetector`] as
/// having no caller and it was not obvious from that alone whether the bridge
/// *angle* was being optimised at all. It is: the live path is
/// [`detect_bridging_direction`], called from `LayerRegion::process_external_surfaces`,
/// not the detector. Both agree on this fixture, and both are pinned here.
#[cfg(test)]
mod bridge_pillars_tests {
    use super::*;
    use crate::clipper_utils::union_ex;
    use crate::libslic3r::scaled;
    use crate::triangle_mesh_slicer::{slice_mesh_at, MeshSlicingParams};

    /// The slab's underside, and the pillar tops it lands on.
    ///
    /// `rotate_deg` turns the mesh about Z first, which is how the "does the
    /// angle follow the geometry" half of the proof changes the span direction
    /// without editing the pinned fixture.
    fn bridge_and_anchors(rotate_deg: f64) -> (ExPolygons, ExPolygons) {
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../tests/fixtures/accuracy_validation/M3_bridge_pillars.stl");
        let mut mesh = crate::triangle_mesh::TriangleMesh::read_stl_file(&path, true)
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        if rotate_deg != 0. {
            let (s, c) = rotate_deg.to_radians().sin_cos();
            for v in mesh.its.vertices.iter_mut() {
                let (x, y) = (v.x as f64, v.y as f64);
                v.x = (x * c - y * s) as f32;
                v.y = (x * s + y * c) as f32;
            }
        }
        let params = MeshSlicingParams::default();
        // Just under and just over the slab's Z 25 underside.
        let lower = union_ex(&slice_mesh_at(&mesh.its, 24.9, &params)[..]);
        let upper = union_ex(&slice_mesh_at(&mesh.its, 25.1, &params)[..]);
        assert_eq!(lower.len(), 2, "below the slab there are two separate pillars");
        assert_eq!(upper.len(), 1, "the slab is one island");

        let bridge = union_ex(&diff(&upper, &lower, ApplySafetyOffset::No)[..]);
        let anchors = union_ex(&intersection(&upper, &lower, ApplySafetyOffset::No)[..]);
        assert_eq!(bridge.len(), 1, "one bridge region, the span between the pillars");
        assert_eq!(anchors.len(), 2, "anchored on the two pillar tops");
        (bridge, anchors)
    }

    /// The angle of a direction vector, folded into `[0, 180)` degrees.
    fn dir_deg(d: Vec2d) -> f64 {
        d.y.atan2(d.x).to_degrees().rem_euclid(180.)
    }

    /// The live path: `LayerRegion::process_external_surfaces` sets every bridge
    /// surface's `bridge_angle` from this function. On the unrotated fixture the
    /// span is along X, so the bridge lines must be too.
    #[test]
    fn detect_bridging_direction_spans_the_gap_not_the_short_side() {
        let (bridge, anchors) = bridge_and_anchors(0.);
        let (dir, _cost) = detect_bridging_direction_polygons(
            &to_polygons_expolygons(&bridge),
            &to_polygons_expolygons(&anchors),
        );
        let deg = dir_deg(dir);
        assert!(
            !(5. ..=175.).contains(&deg),
            "the 30 mm span runs along X, so the bridge lines must too; got {deg:.1} deg"
        );
    }

    /// The other half of the proof: the answer is a property of the geometry, not
    /// a constant. Turn the part 90 degrees and the bridge lines turn with it.
    #[test]
    fn detect_bridging_direction_follows_the_span_when_the_part_is_rotated() {
        let (b0, a0) = bridge_and_anchors(0.);
        let (b90, a90) = bridge_and_anchors(90.);
        let d0 = dir_deg(
            detect_bridging_direction_polygons(&to_polygons_expolygons(&b0), &to_polygons_expolygons(&a0)).0,
        );
        let d90 = dir_deg(
            detect_bridging_direction_polygons(&to_polygons_expolygons(&b90), &to_polygons_expolygons(&a90))
                .0,
        );
        let turned = (d90 - d0).rem_euclid(180.);
        assert!(
            (turned - 90.).abs() < 5.,
            "rotating the part by 90 deg must turn the bridge direction with it: \
             {d0:.1} deg -> {d90:.1} deg (turned {turned:.1} deg)"
        );
    }

    /// [`BridgeDetector`] itself, on the same fixture. `process_no_bridge` is its
    /// only live caller and runs only under `counterbore_hole_bridging`, so this
    /// is the one place the struct is exercised on real geometry: it agrees with
    /// the free function above, which is the point.
    ///
    /// `detect_angle` measures CCW from the X axis and the detector folds the
    /// half-circle, so "along X" reads as 0 here.
    #[test]
    fn bridge_detector_agrees_with_the_free_function_on_the_pillars() {
        let (bridge, _anchors) = bridge_and_anchors(0.);
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../tests/fixtures/accuracy_validation/M3_bridge_pillars.stl");
        let mesh = crate::triangle_mesh::TriangleMesh::read_stl_file(&path, true)
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        let lower = union_ex(&slice_mesh_at(&mesh.its, 24.9, &MeshSlicingParams::default())[..]);

        // 0.42 mm, the bridge flow width of a 0.4 nozzle at the BBL 0.20 profile.
        let spacing = scaled(0.42);
        let mut bd = BridgeDetector::new_multi(bridge, &lower, spacing);
        assert!(bd.detect_angle(0.), "the pillars anchor the span at both ends");
        let deg = bd.angle.to_degrees().rem_euclid(180.);
        assert!(
            !(5. ..=175.).contains(&deg),
            "BridgeDetector should also span the 30 mm gap along X; got {deg:.1} deg"
        );
        assert!(
            !bd.coverage(-1., true).is_empty(),
            "the chosen angle must cover some of the span"
        );
    }
}

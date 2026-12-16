//! Port of the `ClipperOffset` class of deps_src/clipper/clipper.{hpp,cpp}
//! (OrcaSlicer v2.3.2), including the PrusaSlicer `ShortestEdgeLength`
//! addition and the `Execute(PolyTree&)` / `RemoveOutermostPolygon()` path.
//!
//! Upstream keeps the input contours as `PolyNode`s with a per-node join / end
//! type; here they are a plain vector of [`OffsetNode`]s, which is what the
//! flat `m_polyNodes.Childs` list amounts to.

use crate::clipper::Clipper;
use crate::functions::{orientation, reverse_path};
use crate::int_point::{round, CInt, ClipperPoint, DoublePoint};
use crate::poly_tree::PolyTree;
use crate::{ClipType, ClipperError, EndType, JoinType, Path, Paths, PolyFillType, PolyType};

const PI: f64 = std::f64::consts::PI;
const TWO_PI: f64 = PI * 2.0;
/// `def_arc_tolerance` upstream.
const DEF_ARC_TOLERANCE: f64 = 0.25;
/// `TOLERANCE` upstream (used by `NEAR_ZERO`).
const TOLERANCE: f64 = 1.0e-20;

#[inline]
fn near_zero(val: f64) -> bool {
    val > -TOLERANCE && val < TOLERANCE
}

/// `GetUnitNormal()` upstream.
fn get_unit_normal<P: ClipperPoint>(pt1: &P, pt2: &P) -> DoublePoint {
    if pt2.x() == pt1.x() && pt2.y() == pt1.y() {
        return DoublePoint::new(0.0, 0.0);
    }
    let mut dx = (pt2.x().wrapping_sub(pt1.x())) as f64;
    let mut dy = (pt2.y().wrapping_sub(pt1.y())) as f64;
    let f = 1.0 / (dx * dx + dy * dy).sqrt();
    dx *= f;
    dy *= f;
    DoublePoint::new(dy, -dx)
}

/// One input contour of the offsetter (a `PolyNode` child of `m_polyNodes`
/// upstream, with its `m_jointype` / `m_endtype`).
#[derive(Clone, Debug)]
struct OffsetNode<P> {
    contour: Path<P>,
    join_type: JoinType,
    end_type: EndType,
}

/// `ClipperOffset` upstream.
pub struct ClipperOffset<P: ClipperPoint> {
    /// `MiterLimit` (default 2.0).
    pub miter_limit: f64,
    /// `ArcTolerance` (`roundPrecision`, default 0.25).
    pub arc_tolerance: f64,
    /// `ShortestEdgeLength` (default 0, i.e. only exact duplicates are stripped).
    pub shortest_edge_length: f64,

    dest_polys: Paths<P>,
    src_poly: Path<P>,
    dest_poly: Path<P>,
    normals: Vec<DoublePoint>,
    delta: f64,
    sin_a: f64,
    sin: f64,
    cos: f64,
    miter_lim: f64,
    steps_per_rad: f64,
    /// `m_lowest`: (index of the lowest contour in `poly_nodes`, index of the
    /// lowest point in that contour); `None` when `m_lowest.x() < 0`.
    lowest: Option<(usize, usize)>,
    poly_nodes: Vec<OffsetNode<P>>,
}

impl<P: ClipperPoint> Default for ClipperOffset<P> {
    fn default() -> Self {
        Self::new()
    }
}

impl<P: ClipperPoint> ClipperOffset<P> {
    /// `ClipperOffset(miterLimit = 2.0, roundPrecision = 0.25, shortestEdgeLength = 0.)`.
    pub fn new() -> Self {
        Self::with_params(2.0, 0.25, 0.0)
    }

    /// `ClipperOffset(double miterLimit, double roundPrecision, double shortestEdgeLength)`.
    pub fn with_params(miter_limit: f64, round_precision: f64, shortest_edge_length: f64) -> Self {
        Self {
            miter_limit,
            arc_tolerance: round_precision,
            shortest_edge_length,
            dest_polys: Vec::new(),
            src_poly: Vec::new(),
            dest_poly: Vec::new(),
            normals: Vec::new(),
            delta: 0.0,
            sin_a: 0.0,
            sin: 0.0,
            cos: 0.0,
            miter_lim: 0.0,
            steps_per_rad: 0.0,
            lowest: None,
            poly_nodes: Vec::new(),
        }
    }

    /// `ClipperOffset::Clear()`.
    pub fn clear(&mut self) {
        self.poly_nodes.clear();
        self.lowest = None;
    }

    /// `ClipperOffset::AddPath()`.
    pub fn add_path(&mut self, path: &[P], join_type: JoinType, end_type: EndType) {
        if path.is_empty() {
            return;
        }
        let mut high_i = path.len() - 1;

        // strip duplicate points from path and also get index to the lowest point ...
        let has_shortest_edge_length = self.shortest_edge_length > 0.0;
        let shortest_edge_length2 = if has_shortest_edge_length {
            self.shortest_edge_length * self.shortest_edge_length
        } else {
            0.0
        };
        if end_type == EndType::ClosedLine || end_type == EndType::ClosedPolygon {
            while high_i > 0 {
                let same = if has_shortest_edge_length {
                    let dx = (path[high_i].x().wrapping_sub(path[0].x())) as f64;
                    let dy = (path[high_i].y().wrapping_sub(path[0].y())) as f64;
                    dx * dx + dy * dy < shortest_edge_length2
                } else {
                    path[0].eq_xy(&path[high_i])
                };
                if !same {
                    break;
                }
                high_i -= 1;
            }
        }
        let mut contour: Path<P> = Vec::with_capacity(high_i + 1);
        contour.push(path[0]);
        let mut j = 0usize;
        let mut k = 0usize;
        for pt in path.iter().take(high_i + 1).skip(1) {
            let same = if has_shortest_edge_length {
                let dx = (pt.x().wrapping_sub(contour[j].x())) as f64;
                let dy = (pt.y().wrapping_sub(contour[j].y())) as f64;
                dx * dx + dy * dy < shortest_edge_length2
            } else {
                contour[j].eq_xy(pt)
            };
            if same {
                continue;
            }
            j += 1;
            contour.push(*pt);
            if pt.y() > contour[k].y() || (pt.y() == contour[k].y() && pt.x() < contour[k].x()) {
                k = j;
            }
        }
        if end_type == EndType::ClosedPolygon && j < 2 {
            return;
        }
        self.poly_nodes.push(OffsetNode {
            contour,
            join_type,
            end_type,
        });

        // if this path's lowest pt is lower than all the others then update m_lowest
        if end_type != EndType::ClosedPolygon {
            return;
        }
        let node_idx = self.poly_nodes.len() - 1;
        match self.lowest {
            None => self.lowest = Some((node_idx, k)),
            Some((li, lk)) => {
                let ip = self.poly_nodes[li].contour[lk];
                let new_pt = self.poly_nodes[node_idx].contour[k];
                if new_pt.y() > ip.y() || (new_pt.y() == ip.y() && new_pt.x() < ip.x()) {
                    self.lowest = Some((node_idx, k));
                }
            }
        }
    }

    /// `ClipperOffset::AddPaths()`.
    pub fn add_paths<I>(&mut self, paths: I, join_type: JoinType, end_type: EndType)
    where
        I: IntoIterator,
        I::Item: AsRef<[P]>,
    {
        for path in paths {
            self.add_path(path.as_ref(), join_type, end_type);
        }
    }

    /// `ClipperOffset::FixOrientations()`: fixup orientations of all closed paths
    /// if the orientation of the closed path with the lowermost vertex is wrong.
    fn fix_orientations(&mut self) {
        let lowest_wrong = match self.lowest {
            Some((li, _)) => !orientation(&self.poly_nodes[li].contour),
            None => false,
        };
        if lowest_wrong {
            for node in &mut self.poly_nodes {
                if node.end_type == EndType::ClosedPolygon
                    || (node.end_type == EndType::ClosedLine && orientation(&node.contour))
                {
                    reverse_path(&mut node.contour);
                }
            }
        } else {
            for node in &mut self.poly_nodes {
                if node.end_type == EndType::ClosedLine && !orientation(&node.contour) {
                    reverse_path(&mut node.contour);
                }
            }
        }
    }

    /// Build the clipper used to clean up the raw offset 'corners', shared by both
    /// `Execute` variants. Returns the clipper and whether the outer rectangle was
    /// added (negative offsets).
    fn build_cleanup_clipper(&mut self, delta: f64) -> Result<Clipper<'static, P>, ClipperError> {
        self.fix_orientations();
        self.do_offset(delta);

        // now clean up 'corners' ...
        let mut clpr = Clipper::<P>::new();
        clpr.add_paths(&self.dest_polys, PolyType::Subject, true)?;
        if delta <= 0.0 {
            let r = clpr.get_bounds();
            let outer: Path<P> = vec![
                P::from_xy(r.left.wrapping_sub(10), r.bottom.wrapping_add(10)),
                P::from_xy(r.right.wrapping_add(10), r.bottom.wrapping_add(10)),
                P::from_xy(r.right.wrapping_add(10), r.top.wrapping_sub(10)),
                P::from_xy(r.left.wrapping_sub(10), r.top.wrapping_sub(10)),
            ];
            clpr.add_path(&outer, PolyType::Subject, true)?;
            clpr.set_reverse_solution(true);
        }
        Ok(clpr)
    }

    /// `ClipperOffset::Execute(Paths&, double)`.
    pub fn execute(&mut self, solution: &mut Paths<P>, delta: f64) -> Result<(), ClipperError> {
        solution.clear();
        let mut clpr = self.build_cleanup_clipper(delta)?;
        if delta > 0.0 {
            clpr.execute(
                ClipType::Union,
                solution,
                PolyFillType::Positive,
                PolyFillType::Positive,
            )?;
        } else {
            clpr.execute(
                ClipType::Union,
                solution,
                PolyFillType::Negative,
                PolyFillType::Negative,
            )?;
            if !solution.is_empty() {
                solution.remove(0);
            }
        }
        Ok(())
    }

    /// `ClipperOffset::Execute(PolyTree&, double)`.
    pub fn execute_poly_tree(&mut self, solution: &mut PolyTree<P>, delta: f64) -> Result<(), ClipperError> {
        solution.clear();
        let mut clpr = self.build_cleanup_clipper(delta)?;
        if delta > 0.0 {
            clpr.execute_poly_tree(
                ClipType::Union,
                solution,
                PolyFillType::Positive,
                PolyFillType::Positive,
            )?;
        } else {
            clpr.execute_poly_tree(
                ClipType::Union,
                solution,
                PolyFillType::Negative,
                PolyFillType::Negative,
            )?;
            // remove the outer PolyNode rectangle ...
            solution.remove_outermost_polygon();
        }
        Ok(())
    }

    /// `ClipperOffset::DoOffset()`.
    fn do_offset(&mut self, delta: f64) {
        self.dest_polys.clear();
        self.delta = delta;

        // if Zero offset, just copy any CLOSED polygons to m_p and return ...
        if near_zero(delta) {
            self.dest_polys.reserve(self.poly_nodes.len());
            for node in &self.poly_nodes {
                if node.end_type == EndType::ClosedPolygon {
                    self.dest_polys.push(node.contour.clone());
                }
            }
            return;
        }

        // see offset_triginometry3.svg in the documentation folder ...
        self.miter_lim = if self.miter_limit > 2.0 {
            2.0 / (self.miter_limit * self.miter_limit)
        } else {
            0.5
        };

        let y = if self.arc_tolerance <= 0.0 {
            DEF_ARC_TOLERANCE
        } else if self.arc_tolerance > delta.abs() * DEF_ARC_TOLERANCE {
            delta.abs() * DEF_ARC_TOLERANCE
        } else {
            self.arc_tolerance
        };
        // see offset_triginometry2.svg in the documentation folder ...
        let mut steps = PI / (1.0 - y / delta.abs()).acos();
        if steps > delta.abs() * PI {
            steps = delta.abs() * PI; // ie excessive precision check
        }
        self.sin = (TWO_PI / steps).sin();
        self.cos = (TWO_PI / steps).cos();
        self.steps_per_rad = steps / TWO_PI;
        if delta < 0.0 {
            self.sin = -self.sin;
        }

        self.dest_polys.reserve(self.poly_nodes.len() * 2);
        for i in 0..self.poly_nodes.len() {
            let (join_type, end_type) = (self.poly_nodes[i].join_type, self.poly_nodes[i].end_type);
            self.src_poly.clone_from(&self.poly_nodes[i].contour);

            let len = self.src_poly.len();
            if len == 0 || (delta <= 0.0 && (len < 3 || end_type != EndType::ClosedPolygon)) {
                continue;
            }

            self.dest_poly.clear();
            if len == 1 {
                if join_type == JoinType::Round {
                    let mut x = 1.0;
                    let mut y = 0.0;
                    let mut j: CInt = 1;
                    while (j as f64) <= steps {
                        self.dest_poly.push(P::from_xy(
                            round(self.src_poly[0].x() as f64 + x * delta),
                            round(self.src_poly[0].y() as f64 + y * delta),
                        ));
                        let x2 = x;
                        x = x * self.cos - self.sin * y;
                        y = x2 * self.sin + y * self.cos;
                        j += 1;
                    }
                } else {
                    let mut x = -1.0;
                    let mut y = -1.0;
                    for _ in 0..4 {
                        self.dest_poly.push(P::from_xy(
                            round(self.src_poly[0].x() as f64 + x * delta),
                            round(self.src_poly[0].y() as f64 + y * delta),
                        ));
                        if x < 0.0 {
                            x = 1.0;
                        } else if y < 0.0 {
                            y = 1.0;
                        } else {
                            x = -1.0;
                        }
                    }
                }
                self.dest_polys.push(self.dest_poly.clone());
                continue;
            }
            // build m_normals ...
            self.normals.clear();
            self.normals.reserve(len);
            for j in 0..len - 1 {
                self.normals
                    .push(get_unit_normal(&self.src_poly[j], &self.src_poly[j + 1]));
            }
            if end_type == EndType::ClosedLine || end_type == EndType::ClosedPolygon {
                self.normals
                    .push(get_unit_normal(&self.src_poly[len - 1], &self.src_poly[0]));
            } else {
                self.normals.push(self.normals[len - 2]);
            }

            if end_type == EndType::ClosedPolygon {
                let mut k = len - 1;
                for j in 0..len {
                    self.offset_point(j, &mut k, join_type);
                }
                self.dest_polys.push(self.dest_poly.clone());
            } else if end_type == EndType::ClosedLine {
                let mut k = len - 1;
                for j in 0..len {
                    self.offset_point(j, &mut k, join_type);
                }
                self.dest_polys.push(self.dest_poly.clone());
                self.dest_poly.clear();
                // re-build m_normals ...
                let n = self.normals[len - 1];
                for j in (1..len).rev() {
                    self.normals[j] = DoublePoint::new(-self.normals[j - 1].x, -self.normals[j - 1].y);
                }
                self.normals[0] = DoublePoint::new(-n.x, -n.y);
                k = 0;
                for j in (0..len).rev() {
                    self.offset_point(j, &mut k, join_type);
                }
                self.dest_polys.push(self.dest_poly.clone());
            } else {
                let mut k = 0usize;
                for j in 1..len - 1 {
                    self.offset_point(j, &mut k, join_type);
                }

                if end_type == EndType::OpenButt {
                    let j = len - 1;
                    let pt1 = P::from_xy(
                        round(self.src_poly[j].x() as f64 + self.normals[j].x * delta),
                        round(self.src_poly[j].y() as f64 + self.normals[j].y * delta),
                    );
                    self.dest_poly.push(pt1);
                    let pt1 = P::from_xy(
                        round(self.src_poly[j].x() as f64 - self.normals[j].x * delta),
                        round(self.src_poly[j].y() as f64 - self.normals[j].y * delta),
                    );
                    self.dest_poly.push(pt1);
                } else {
                    let j = len - 1;
                    k = len - 2;
                    self.sin_a = 0.0;
                    self.normals[j] = DoublePoint::new(-self.normals[j].x, -self.normals[j].y);
                    if end_type == EndType::OpenSquare {
                        self.do_square(j, k);
                    } else {
                        self.do_round(j, k);
                    }
                }

                // re-build m_normals ...
                for j in (1..len).rev() {
                    self.normals[j] = DoublePoint::new(-self.normals[j - 1].x, -self.normals[j - 1].y);
                }
                self.normals[0] = DoublePoint::new(-self.normals[1].x, -self.normals[1].y);

                k = len - 1;
                for j in (1..k).rev() {
                    self.offset_point(j, &mut k, join_type);
                }

                if end_type == EndType::OpenButt {
                    let pt1 = P::from_xy(
                        round(self.src_poly[0].x() as f64 - self.normals[0].x * delta),
                        round(self.src_poly[0].y() as f64 - self.normals[0].y * delta),
                    );
                    self.dest_poly.push(pt1);
                    let pt1 = P::from_xy(
                        round(self.src_poly[0].x() as f64 + self.normals[0].x * delta),
                        round(self.src_poly[0].y() as f64 + self.normals[0].y * delta),
                    );
                    self.dest_poly.push(pt1);
                } else {
                    self.sin_a = 0.0;
                    if end_type == EndType::OpenSquare {
                        self.do_square(0, 1);
                    } else {
                        self.do_round(0, 1);
                    }
                }
                self.dest_polys.push(self.dest_poly.clone());
            }
        }
    }

    /// `ClipperOffset::OffsetPoint()`.
    // Upstream's `else if` ladder, not a `clamp()`: the two saturating branches are
    // only reached when the first `if` did not match, and `clamp()` would also
    // differ on NaN.
    #[allow(clippy::manual_clamp)]
    fn offset_point(&mut self, j: usize, k: &mut usize, jointype: JoinType) {
        let (nk, nj) = (self.normals[*k], self.normals[j]);
        // cross product ...
        self.sin_a = nk.x * nj.y - nj.x * nk.y;
        if (self.sin_a * self.delta).abs() < 1.0 {
            // dot product ...
            let cos_a = nk.x * nj.x + nj.y * nk.y;
            if cos_a > 0.0 {
                // angle => 0 degrees
                self.dest_poly.push(P::from_xy(
                    round(self.src_poly[j].x() as f64 + nk.x * self.delta),
                    round(self.src_poly[j].y() as f64 + nk.y * self.delta),
                ));
                return;
            }
            // else angle => 180 degrees
        } else if self.sin_a > 1.0 {
            self.sin_a = 1.0;
        } else if self.sin_a < -1.0 {
            self.sin_a = -1.0;
        }

        if self.sin_a * self.delta < 0.0 {
            self.dest_poly.push(P::from_xy(
                round(self.src_poly[j].x() as f64 + nk.x * self.delta),
                round(self.src_poly[j].y() as f64 + nk.y * self.delta),
            ));
            self.dest_poly.push(self.src_poly[j]);
            self.dest_poly.push(P::from_xy(
                round(self.src_poly[j].x() as f64 + nj.x * self.delta),
                round(self.src_poly[j].y() as f64 + nj.y * self.delta),
            ));
        } else {
            match jointype {
                JoinType::Miter => {
                    let r = 1.0 + (nj.x * nk.x + nj.y * nk.y);
                    if r >= self.miter_lim {
                        self.do_miter(j, *k, r);
                    } else {
                        self.do_square(j, *k);
                    }
                }
                JoinType::Square => self.do_square(j, *k),
                JoinType::Round => self.do_round(j, *k),
            }
        }
        *k = j;
    }

    /// `ClipperOffset::DoSquare()`.
    fn do_square(&mut self, j: usize, k: usize) {
        let (nk, nj) = (self.normals[k], self.normals[j]);
        let dx = (self.sin_a.atan2(nk.x * nj.x + nk.y * nj.y) / 4.0).tan();
        self.dest_poly.push(P::from_xy(
            round(self.src_poly[j].x() as f64 + self.delta * (nk.x - nk.y * dx)),
            round(self.src_poly[j].y() as f64 + self.delta * (nk.y + nk.x * dx)),
        ));
        self.dest_poly.push(P::from_xy(
            round(self.src_poly[j].x() as f64 + self.delta * (nj.x + nj.y * dx)),
            round(self.src_poly[j].y() as f64 + self.delta * (nj.y - nj.x * dx)),
        ));
    }

    /// `ClipperOffset::DoMiter()`.
    fn do_miter(&mut self, j: usize, k: usize, r: f64) {
        let (nk, nj) = (self.normals[k], self.normals[j]);
        let q = self.delta / r;
        self.dest_poly.push(P::from_xy(
            round(self.src_poly[j].x() as f64 + (nk.x + nj.x) * q),
            round(self.src_poly[j].y() as f64 + (nk.y + nj.y) * q),
        ));
    }

    /// `ClipperOffset::DoRound()`.
    fn do_round(&mut self, j: usize, k: usize) {
        let (nk, nj) = (self.normals[k], self.normals[j]);
        let a = self.sin_a.atan2(nk.x * nj.x + nk.y * nj.y);
        let steps = round(self.steps_per_rad * a.abs()).max(1);

        let mut x = nk.x;
        let mut y = nk.y;
        for _ in 0..steps {
            self.dest_poly.push(P::from_xy(
                round(self.src_poly[j].x() as f64 + x * self.delta),
                round(self.src_poly[j].y() as f64 + y * self.delta),
            ));
            let x2 = x;
            x = x * self.cos - self.sin * y;
            y = x2 * self.sin + y * self.cos;
        }
        self.dest_poly.push(P::from_xy(
            round(self.src_poly[j].x() as f64 + nj.x * self.delta),
            round(self.src_poly[j].y() as f64 + nj.y * self.delta),
        ));
    }
}

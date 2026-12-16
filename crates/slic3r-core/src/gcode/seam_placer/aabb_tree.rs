//! Port of the parts of libslic3r/AABBTreeIndirect.hpp that
//! libslic3r/GCode/SeamPlacer.cpp uses, plus the one `AABBTreeLines` query it
//! needs.
//!
//! `AABBTreeIndirect.hpp` has no module of its own in this crate yet, and the
//! seam placer's visibility model is unusable without a real ray-casting
//! acceleration structure (30 000 samples x 25 rays each), so the pieces it
//! needs are ported here:
//!
//! * [`Tree3f`] - `AABBTreeIndirect::Tree<3, float>`, the implicit balanced tree
//!   with the QuickSelect median split.
//! * [`build_aabb_tree_over_indexed_triangle_set`].
//! * [`intersect_ray_first_hit`] / [`intersect_ray_all_hits`] and the Moller
//!   `intersect_triangle` they share.
//! * [`is_any_triangle_in_radius`] and its `closest_point_to_triangle` /
//!   `squared_distance_to_indexed_primitives_recursive` support.
//!
//! Not ported (nothing in the seam placer reaches them): the 2D
//! `BoundingBoxWrapper`, `squared_distance_to_indexed_triangle_set`,
//! `all_triangles_in_radius`, `get_candidate_idxs` and the
//! `traverse`/`Intersecting`/`Within` predicates.
//!
//! [`LinesDistancer`] is a deliberate *deviation*: upstream's
//! `AABBTreeLines::LinesDistancer<Linef>` is a second AABB tree over 2D
//! segments, used once per perimeter point in
//! `calculate_overhangs_and_layer_embedding`. It is implemented here as a linear
//! scan with the same predicates, which turns each query from `O(log n)` into
//! `O(n)` but returns the identical value - the tree only prunes, and the
//! `outside()` ray-crossing count is additive over the lines with the same
//! short-circuit on a degenerate hit. Other agents in this repo took the same
//! linear-scan route where `AABBTreeLines` was needed.

use crate::point::{Vec2d, Vec3d, Vec3f};

/// `igl::Hit`, reduced to the three fields libslic3r reads.
#[derive(Debug, Clone, Copy, Default)]
pub struct Hit {
    /// Index of the face that was hit.
    pub id: i32,
    pub u: f32,
    pub v: f32,
    /// Ray parameter of the hit.
    pub t: f32,
}

/// `Tree::npos`: node is not used.
const NPOS: usize = usize::MAX;
/// `Tree::inner`: inner node (not a leaf).
const INNER: usize = usize::MAX - 1;

/// An axis aligned box of `Vec3f`, standing in for `Eigen::AlignedBox<float, 3>`.
#[derive(Debug, Clone, Copy)]
pub struct Box3f {
    pub min: Vec3f,
    pub max: Vec3f,
}

impl Default for Box3f {
    fn default() -> Self {
        Self {
            min: Vec3f::new(f32::MAX, f32::MAX, f32::MAX),
            max: Vec3f::new(-f32::MAX, -f32::MAX, -f32::MAX),
        }
    }
}

impl Box3f {
    #[inline]
    fn from_point(p: Vec3f) -> Self {
        Self { min: p, max: p }
    }
    /// `AlignedBox::extend(point)`.
    #[inline]
    fn extend_point(&mut self, p: Vec3f) {
        self.min = self.min.cwise_min(p);
        self.max = self.max.cwise_max(p);
    }
    /// `AlignedBox::extend(box)`.
    #[inline]
    fn extend_box(&mut self, b: &Box3f) {
        self.min = self.min.cwise_min(b.min);
        self.max = self.max.cwise_max(b.max);
    }
    /// `AlignedBox::diagonal()`.
    #[inline]
    fn diagonal(&self) -> Vec3f {
        self.max - self.min
    }
    /// `AlignedBox::contains(point)`.
    #[inline]
    fn contains(&self, p: Vec3f) -> bool {
        (0..3).all(|i| self.min[i] <= p[i] && p[i] <= self.max[i])
    }
    /// `AlignedBox::squaredExteriorDistance(point)`.
    #[inline]
    fn squared_exterior_distance(&self, p: Vec3f) -> f32 {
        let mut acc = 0.0f32;
        for i in 0..3 {
            let d = if p[i] < self.min[i] {
                self.min[i] - p[i]
            } else if p[i] > self.max[i] {
                p[i] - self.max[i]
            } else {
                0.0
            };
            acc += d * d;
        }
        acc
    }
}

/// `Tree<3, float>::Node`.
#[derive(Debug, Clone, Copy)]
struct Node {
    idx: usize,
    bbox: Box3f,
}

impl Default for Node {
    fn default() -> Self {
        Self {
            idx: NPOS,
            bbox: Box3f::default(),
        }
    }
}

impl Node {
    #[inline]
    fn is_valid(&self) -> bool {
        self.idx != NPOS
    }
    #[inline]
    fn is_inner(&self) -> bool {
        self.idx == INNER
    }
    #[inline]
    fn is_leaf(&self) -> bool {
        !self.is_inner()
    }
}

/// `AABBTreeIndirect::Tree<3, float>`, the implicit balanced tree.
#[derive(Debug, Clone, Default)]
pub struct Tree3f {
    nodes: Vec<Node>,
}

/// `build_aabb_tree_over_indexed_triangle_set`'s internal `InputType`.
#[derive(Debug, Clone, Copy)]
struct InputNode {
    idx: usize,
    bbox: Box3f,
    centroid: Vec3f,
}

/// `next_highest_power_of_2` from `Utils.hpp`.
fn next_highest_power_of_2(v: usize) -> usize {
    if v == 0 {
        1
    } else {
        v.next_power_of_two()
    }
}

impl Tree3f {
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// `Tree::build_modify_input(input)`.
    fn build(mut input: Vec<InputNode>) -> Self {
        let mut tree = Tree3f { nodes: Vec::new() };
        if !input.is_empty() {
            // Allocate enough memory for a full binary tree.
            tree.nodes = vec![Node::default(); next_highest_power_of_2(input.len()) * 2 - 1];
            let right = input.len() - 1;
            tree.build_recursive(&mut input, 0, 0, right);
        }
        tree
    }

    /// `Tree::build_recursive(input, node, left, right)`: split the input by an
    /// axis aligned plane along the longest dimension of its bounding box.
    fn build_recursive(&mut self, input: &mut [InputNode], node: usize, left: usize, right: usize) {
        debug_assert!(node < self.nodes.len());
        debug_assert!(left <= right);

        if left == right {
            // Insert a node into the balanced tree.
            self.nodes[node].idx = input[left].idx;
            self.nodes[node].bbox = input[left].bbox;
            return;
        }

        // Calculate the bounding box of the input.
        let mut bbox = input[left].bbox;
        for item in input.iter().take(right + 1).skip(left + 1) {
            bbox.extend_box(&item.bbox);
        }
        // `bbox.diagonal().maxCoeff(&dimension)`: Eigen's maxCoeff reports the
        // *first* index attaining the maximum, so ties pick the lower axis.
        let diag = bbox.diagonal();
        let mut dimension = 0usize;
        for i in 1..3 {
            if diag[i] > diag[dimension] {
                dimension = i;
            }
        }

        // Partition into left / right pieces of the same length.
        let center = (left + right) / 2;
        partition_input(input, dimension, left, right, center);
        // An inner node references no input entity.
        self.nodes[node].idx = INNER;
        self.nodes[node].bbox = bbox;
        self.build_recursive(input, node * 2 + 1, left, center);
        self.build_recursive(input, node * 2 + 2, center + 1, right);
    }
}

/// `Tree::partition_input`: QuickSelect with a median-of-three pivot, the same
/// routine as `KDTreeIndirect::partition_input` including the `right <= left + 2`
/// early break and the wrapping `right = i - 1` (see the note in
/// [`super::kd_tree`]).
fn partition_input(input: &mut [InputNode], dimension: usize, mut left: usize, mut right: usize, k: usize) {
    while left < right {
        let center = (left + right) / 2;
        let pivot;
        {
            let mut left_value = input[left].centroid[dimension];
            let mut center_value = input[center].centroid[dimension];
            let mut right_value = input[right].centroid[dimension];
            if left_value > center_value {
                input.swap(left, center);
                std::mem::swap(&mut left_value, &mut center_value);
            }
            if left_value > right_value {
                input.swap(left, right);
                right_value = left_value;
            }
            if center_value > right_value {
                input.swap(center, right);
                center_value = right_value;
            }
            pivot = center_value;
        }
        if right <= left + 2 {
            break;
        }
        let mut i = left;
        let mut j = right - 1;
        input.swap(center, j);
        loop {
            loop {
                i += 1;
                if input[i].centroid[dimension] >= pivot {
                    break;
                }
            }
            loop {
                j -= 1;
                if !(input[j].centroid[dimension] > pivot && i < j) {
                    break;
                }
            }
            if i >= j {
                break;
            }
            input.swap(i, j);
        }
        input.swap(i, right - 1);
        match k.cmp(&i) {
            std::cmp::Ordering::Less => right = i.saturating_sub(1),
            std::cmp::Ordering::Equal => break,
            std::cmp::Ordering::Greater => left = i + 1,
        }
    }
}

/// `build_aabb_tree_over_indexed_triangle_set(vertices, faces, eps = 0)`,
/// balancing on triangle centroids.
pub fn build_aabb_tree_over_indexed_triangle_set(vertices: &[Vec3f], faces: &[[i32; 3]]) -> Tree3f {
    let mut input: Vec<InputNode> = Vec::with_capacity(faces.len());
    for (i, face) in faces.iter().enumerate() {
        let v1 = vertices[face[0] as usize];
        let v2 = vertices[face[1] as usize];
        let v3 = vertices[face[2] as usize];
        let mut bbox = Box3f::from_point(v1);
        bbox.extend_point(v2);
        bbox.extend_point(v3);
        // `n.m_centroid = (1./3.) * (v1 + v2 + v3)`, evaluated in float.
        let centroid = (v1 + v2 + v3) * (1.0 / 3.0);
        input.push(InputNode {
            idx: i,
            bbox,
            centroid,
        });
    }
    Tree3f::build(input)
}

// ---------------------------------------------------------------------------
// ray queries
// ---------------------------------------------------------------------------

/// `ray_box_intersect_invdir(origin, inv_dir, box, t0, t1)`, the box/ray test of
/// Williams et al. Upstream takes `box` by value and swaps its bounds in place;
/// the same is done here on a local copy.
///
/// `Scalar` is `RayIntersectorType::VectorType::Scalar` upstream, and the seam
/// placer's queries pass a `Vec3d` ray (`SeamPlacer.cpp:180-183, 191-199`), so
/// the node's `float` box is cast up and the whole test runs in `f64`.
#[allow(clippy::needless_range_loop)]
fn ray_box_intersect_invdir(
    origin: Vec3d,
    inv_dir: Vec3d,
    mut bmin: Vec3d,
    mut bmax: Vec3d,
    t0: f64,
    t1: f64,
) -> bool {
    if inv_dir.x < 0.0 {
        std::mem::swap(&mut bmin.x, &mut bmax.x);
    }
    if inv_dir.y < 0.0 {
        std::mem::swap(&mut bmin.y, &mut bmax.y);
    }
    let mut tmin = (bmin.x - origin.x) * inv_dir.x;
    let tymax = (bmax.y - origin.y) * inv_dir.y;
    if tmin > tymax {
        return false;
    }
    let mut tmax = (bmax.x - origin.x) * inv_dir.x;
    let tymin = (bmin.y - origin.y) * inv_dir.y;
    if tymin > tmax {
        return false;
    }
    if tymin > tmin {
        tmin = tymin;
    }
    if tymax < tmax {
        tmax = tymax;
    }
    if inv_dir.z < 0.0 {
        std::mem::swap(&mut bmin.z, &mut bmax.z);
    }
    let tzmin = (bmin.z - origin.z) * inv_dir.z;
    if tzmin > tmax {
        return false;
    }
    let tzmax = (bmax.z - origin.z) * inv_dir.z;
    if tmin > tzmax {
        return false;
    }
    if tzmin > tmin {
        tmin = tzmin;
    }
    if tzmax < tmax {
        tmax = tzmax;
    }
    tmin < t1 && tmax > t0
}

/// `intersect_triangle(orig, dir, vert0, vert1, vert2, t, u, v, eps)`, derived
/// from Moller's `intersect_triangle1`.
///
/// Upstream's overload set always widens to `double` before doing the work, even
/// for a float mesh and a float ray, so the arithmetic here is `f64` too.
#[allow(clippy::too_many_arguments)]
fn intersect_triangle(
    orig: Vec3d,
    dir: Vec3d,
    vert0: Vec3f,
    vert1: Vec3f,
    vert2: Vec3f,
    eps: f64,
) -> Option<(f64, f64, f64)> {
    let vert0 = vert0.cast::<f64>();
    let vert1 = vert1.cast::<f64>();
    let vert2 = vert2.cast::<f64>();

    // Vectors for the two edges sharing vert0.
    let edge1 = vert1 - vert0;
    let edge2 = vert2 - vert0;
    // Begin calculating the determinant - also used for the U parameter.
    let pvec = dir.cross(edge2);
    // If the determinant is near zero the ray lies in the plane of the triangle.
    let det = edge1.dot(pvec);
    let mut u;
    let v;
    let qvec;

    if det > eps {
        let tvec = orig - vert0;
        u = tvec.dot(pvec);
        if u < 0.0 || u > det {
            return None;
        }
        qvec = tvec.cross(edge1);
        v = dir.dot(qvec);
        if v < 0.0 || u + v > det {
            return None;
        }
    } else if det < -eps {
        let tvec = orig - vert0;
        u = tvec.dot(pvec);
        if u > 0.0 || u < det {
            return None;
        }
        qvec = tvec.cross(edge1);
        v = dir.dot(qvec);
        if v > 0.0 || u + v < det {
            return None;
        }
    } else {
        // The ray is parallel to the plane of the triangle.
        return None;
    }

    let inv_det = 1.0 / det;
    let t = edge2.dot(qvec) * inv_det;
    u *= inv_det;
    let v = v * inv_det;
    Some((t, u, v))
}

/// `intersect_triangle_epsilon(tree)`.
pub fn intersect_triangle_epsilon(tree: &Tree3f) -> f64 {
    let mut eps = 0.000001f64;
    if !tree.is_empty() {
        let bbox = &tree.nodes[0].bbox;
        let l = f64::from((bbox.max - bbox.min).max_coeff());
        if l > 0.0 {
            eps /= l * l;
        }
    }
    eps
}

struct RayIntersector<'a> {
    vertices: &'a [Vec3f],
    faces: &'a [[i32; 3]],
    tree: &'a Tree3f,
    origin: Vec3d,
    dir: Vec3d,
    invdir: Vec3d,
    eps: f64,
}

/// `intersect_ray_recursive_first_hit(ray_intersector, node_idx, min_t, hit)`.
///
/// `min_t` is `Scalar`, i.e. `f64` for the seam placer's `Vec3d` ray, even though
/// it is only ever assigned from `igl::Hit::t`, a `float`.
fn intersect_ray_recursive_first_hit(
    ri: &RayIntersector<'_>,
    node_idx: usize,
    mut min_t: f64,
    hit: &mut Hit,
) -> bool {
    let node = &ri.tree.nodes[node_idx];
    debug_assert!(node.is_valid());

    if !ray_box_intersect_invdir(
        ri.origin,
        ri.invdir,
        node.bbox.min.cast::<f64>(),
        node.bbox.max.cast::<f64>(),
        0.0,
        min_t,
    ) {
        return false;
    }

    if node.is_leaf() {
        let face = ri.faces[node.idx];
        if let Some((t, u, v)) = intersect_triangle(
            ri.origin,
            ri.dir,
            ri.vertices[face[0] as usize],
            ri.vertices[face[1] as usize],
            ri.vertices[face[2] as usize],
            ri.eps,
        ) {
            if t > 0.0 {
                *hit = Hit {
                    id: node.idx as i32,
                    u: u as f32,
                    v: v as f32,
                    t: t as f32,
                };
                return true;
            }
        }
        false
    } else {
        let left = node_idx * 2 + 1;
        let right = left + 1;
        let mut left_hit = Hit::default();
        let mut right_hit = Hit::default();
        let mut left_ret = intersect_ray_recursive_first_hit(ri, left, min_t, &mut left_hit);
        if left_ret && f64::from(left_hit.t) < min_t {
            min_t = f64::from(left_hit.t);
            *hit = left_hit;
        } else {
            left_ret = false;
        }
        let mut right_ret = intersect_ray_recursive_first_hit(ri, right, min_t, &mut right_hit);
        if right_ret && f64::from(right_hit.t) < min_t {
            *hit = right_hit;
        } else {
            right_ret = false;
        }
        left_ret || right_ret
    }
}

/// `intersect_ray_first_hit(vertices, faces, tree, origin, dir, hit, eps)`.
pub fn intersect_ray_first_hit(
    vertices: &[Vec3f],
    faces: &[[i32; 3]],
    tree: &Tree3f,
    origin: Vec3d,
    dir: Vec3d,
    eps: f64,
) -> Option<Hit> {
    if tree.is_empty() {
        return None;
    }
    let ri = RayIntersector {
        vertices,
        faces,
        tree,
        origin,
        dir,
        invdir: Vec3d::new(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z),
        eps,
    };
    let mut hit = Hit::default();
    if intersect_ray_recursive_first_hit(&ri, 0, f64::INFINITY, &mut hit) {
        Some(hit)
    } else {
        None
    }
}

/// `intersect_ray_recursive_all_hits(ray_intersector, node_idx)`.
fn intersect_ray_recursive_all_hits(ri: &RayIntersector<'_>, node_idx: usize, hits: &mut Vec<Hit>) {
    let node = &ri.tree.nodes[node_idx];
    debug_assert!(node.is_valid());

    if !ray_box_intersect_invdir(
        ri.origin,
        ri.invdir,
        node.bbox.min.cast::<f64>(),
        node.bbox.max.cast::<f64>(),
        0.0,
        f64::INFINITY,
    ) {
        return;
    }

    if node.is_leaf() {
        let face = ri.faces[node.idx];
        if let Some((t, u, v)) = intersect_triangle(
            ri.origin,
            ri.dir,
            ri.vertices[face[0] as usize],
            ri.vertices[face[1] as usize],
            ri.vertices[face[2] as usize],
            ri.eps,
        ) {
            if t > 0.0 {
                hits.push(Hit {
                    id: node.idx as i32,
                    u: u as f32,
                    v: v as f32,
                    t: t as f32,
                });
            }
        }
    } else {
        let left = node_idx * 2 + 1;
        let right = left + 1;
        intersect_ray_recursive_all_hits(ri, left, hits);
        intersect_ray_recursive_all_hits(ri, right, hits);
    }
}

/// `intersect_ray_all_hits(vertices, faces, tree, origin, dir, hits, eps)`: all
/// intersections, sorted by the ray parameter.
pub fn intersect_ray_all_hits(
    vertices: &[Vec3f],
    faces: &[[i32; 3]],
    tree: &Tree3f,
    origin: Vec3d,
    dir: Vec3d,
    hits: &mut Vec<Hit>,
    eps: f64,
) -> bool {
    hits.clear();
    if tree.is_empty() {
        return false;
    }
    let ri = RayIntersector {
        vertices,
        faces,
        tree,
        origin,
        dir,
        invdir: Vec3d::new(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z),
        eps,
    };
    intersect_ray_recursive_all_hits(&ri, 0, hits);
    // Upstream sorts with `std::sort` on `l.t < r.t`; `sort_by` is stable, one
    // of the orders `std::sort` is allowed to produce for equal keys.
    hits.sort_by(|l, r| l.t.partial_cmp(&r.t).unwrap_or(std::cmp::Ordering::Equal));
    !hits.is_empty()
}

// ---------------------------------------------------------------------------
// closest point queries
// ---------------------------------------------------------------------------

/// `closest_point_to_triangle(p, a, b, c)` - Ericson, Real-Time Collision
/// Detection, chapter 5.
fn closest_point_to_triangle(p: Vec3f, a: Vec3f, b: Vec3f, c: Vec3f) -> Vec3f {
    // Check if P is in the vertex region outside A.
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    // Check if P is in the vertex region outside B.
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    // Check if P is in the edge region of AB, if so return the projection.
    let vc = d1 * d4 - d3 * d2;
    if a != b && vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }
    // Check if P is in the vertex region outside C.
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    // Check if P is in the edge region of AC, if so return the projection.
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }
    // Check if P is in the edge region of BC, if so return the projection.
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }
    // P is inside the face region.
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a + ab * v + ac * w
}

struct TriangleSetDistancer<'a> {
    vertices: &'a [Vec3f],
    faces: &'a [[i32; 3]],
    tree: &'a Tree3f,
    origin: Vec3f,
}

impl TriangleSetDistancer<'_> {
    /// `IndexedTriangleSetDistancer::closest_point_to_origin(primitive_index, squared_distance)`.
    fn closest_point_to_origin(&self, primitive_index: usize) -> (Vec3f, f32) {
        let face = self.faces[primitive_index];
        let closest = closest_point_to_triangle(
            self.origin,
            self.vertices[face[0] as usize],
            self.vertices[face[1] as usize],
            self.vertices[face[2] as usize],
        );
        let d = closest - self.origin;
        (closest, d.squared_norm())
    }
}

/// `squared_distance_to_indexed_primitives_recursive(distancer, node_idx, low_sqr_d, up_sqr_d, i, c)`.
fn squared_distance_recursive(
    distancer: &TriangleSetDistancer<'_>,
    node_idx: usize,
    low_sqr_d: f32,
    mut up_sqr_d: f32,
    out_idx: &mut usize,
    out_point: &mut Option<Vec3f>,
) -> f32 {
    if low_sqr_d > up_sqr_d {
        return low_sqr_d;
    }

    let node = &distancer.tree.nodes[node_idx];
    debug_assert!(node.is_valid());
    if node.is_leaf() {
        let (c_candidate, sqr_dist) = distancer.closest_point_to_origin(node.idx);
        if sqr_dist < up_sqr_d {
            *out_idx = node.idx;
            *out_point = Some(c_candidate);
            up_sqr_d = sqr_dist;
        }
    } else {
        let left_node_idx = node_idx * 2 + 1;
        let right_node_idx = left_node_idx + 1;
        let left_bbox = distancer.tree.nodes[left_node_idx].bbox;
        let right_bbox = distancer.tree.nodes[right_node_idx].bbox;

        let mut looked_left = false;
        let mut looked_right = false;

        macro_rules! look {
            ($idx:expr, $flag:ident) => {{
                let mut i_side = 0usize;
                let mut c_side = *out_point;
                let sqr_d_side = squared_distance_recursive(
                    distancer,
                    $idx,
                    low_sqr_d,
                    up_sqr_d,
                    &mut i_side,
                    &mut c_side,
                );
                if sqr_d_side < up_sqr_d {
                    *out_idx = i_side;
                    *out_point = c_side;
                    up_sqr_d = sqr_d_side;
                }
                $flag = true;
            }};
        }

        // Must look left or right if the origin is inside that box.
        if left_bbox.contains(distancer.origin) {
            look!(left_node_idx, looked_left);
        }
        if right_bbox.contains(distancer.origin) {
            look!(right_node_idx, looked_right);
        }
        let left_up_sqr_d = left_bbox.squared_exterior_distance(distancer.origin);
        let right_up_sqr_d = right_bbox.squared_exterior_distance(distancer.origin);
        if left_up_sqr_d < right_up_sqr_d {
            if !looked_left && left_up_sqr_d < up_sqr_d {
                look!(left_node_idx, looked_left);
            }
            if !looked_right && right_up_sqr_d < up_sqr_d {
                look!(right_node_idx, looked_right);
            }
        } else {
            if !looked_right && right_up_sqr_d < up_sqr_d {
                look!(right_node_idx, looked_right);
            }
            if !looked_left && left_up_sqr_d < up_sqr_d {
                look!(left_node_idx, looked_left);
            }
        }
        let _ = (looked_left, looked_right);
    }
    up_sqr_d
}

/// `is_any_triangle_in_radius(vertices, faces, tree, point, max_distance_squared)`.
///
/// Upstream seeds `hit_point` with NaN and returns `hit_point.allFinite()`, i.e.
/// "did any leaf write a closest point"; that is exactly the `Option` here.
pub fn is_any_triangle_in_radius(
    vertices: &[Vec3f],
    faces: &[[i32; 3]],
    tree: &Tree3f,
    point: Vec3f,
    max_distance_squared: f32,
) -> bool {
    if tree.is_empty() {
        return false;
    }
    let distancer = TriangleSetDistancer {
        vertices,
        faces,
        tree,
        origin: point,
    };
    let mut hit_idx = 0usize;
    let mut hit_point: Option<Vec3f> = None;
    squared_distance_recursive(
        &distancer,
        0,
        0.0,
        max_distance_squared,
        &mut hit_idx,
        &mut hit_point,
    );
    hit_point.is_some()
}

// ---------------------------------------------------------------------------
// LinesDistancer (linear scan; see the module doc)
// ---------------------------------------------------------------------------

/// `Linef`: a 2D segment in unscaled coordinates.
#[derive(Debug, Clone, Copy)]
pub struct Linef {
    pub a: Vec2d,
    pub b: Vec2d,
}

/// `AABBTreeLines::LinesDistancer<Linef>` over unscaled 2D segments.
///
/// Deviation from upstream: no acceleration structure, see the module doc. The
/// values returned are the same.
#[derive(Debug, Clone, Default)]
pub struct LinesDistancer {
    lines: Vec<Linef>,
}

impl LinesDistancer {
    pub fn new(lines: Vec<Linef>) -> Self {
        Self { lines }
    }

    /// `point_outside_closed_contours(lines, tree, point)`, the leaf predicate of
    /// `coordinate_aligned_ray_hit_count` summed over every line.
    ///
    /// 1 = outside, -1 = inside, 0 = cannot determine.
    fn outside(&self, point: Vec2d) -> i32 {
        if self.lines.is_empty() {
            return 1;
        }
        match self.ray_hit_count(point, 0) {
            None => 0,
            Some((above, below)) => {
                if above % 2 == 1 && below % 2 == 1 {
                    -1
                } else if above % 2 == 0 && below % 2 == 0 {
                    1
                } else {
                    // Should not happen with closed contours; retry in Y.
                    match self.ray_hit_count(point, 1) {
                        None => 0,
                        Some((above, below)) => {
                            if above % 2 == 1 && below % 2 == 1 {
                                -1
                            } else if above % 2 == 0 && below % 2 == 0 {
                                1
                            } else {
                                0
                            }
                        }
                    }
                }
            }
        }
    }

    /// `coordinate_aligned_ray_hit_count<coordinate>`: hits in the positive and
    /// negative direction of the coordinate-aligned ray, or `None` when the
    /// origin lies exactly on a line.
    fn ray_hit_count(&self, ray_origin: Vec2d, coordinate: usize) -> Option<(i32, i32)> {
        let other = (coordinate + 1) % 2;
        let at = |v: Vec2d, i: usize| if i == 0 { v.x } else { v.y };
        let mut above = 0i32;
        let mut below = 0i32;
        for line in &self.lines {
            let ao = at(line.a, other);
            let bo = at(line.b, other);
            let ro = at(ray_origin, other);
            // The second inequality is non-sharp on purpose: without it a
            // contour border would be counted twice when two lines meet exactly
            // at the point of intersection.
            if ro < ao.min(bo) || ro >= ao.max(bo) {
                continue;
            }
            let ac = at(line.a, coordinate);
            let bc = at(line.b, coordinate);
            let rc = at(ray_origin, coordinate);
            let line_max = ac.max(bc);
            let line_min = ac.min(bc);
            if rc > line_max {
                above += 1;
            } else if rc < line_min {
                below += 1;
            } else {
                // Intersection of the ray with the line. When the ray and the
                // line overlap, `distance_oc` is zero and `val_c` is not finite;
                // upstream then reports the degenerate case.
                let distance_oc = bo - ao;
                let t = (ro - ao) / distance_oc;
                let val_c = ac + t * (bc - ac);
                if rc > val_c {
                    above += 1;
                } else if rc < val_c {
                    below += 1;
                } else {
                    // The ray origin is on the boundary.
                    return None;
                }
            }
        }
        Some((above, below))
    }

    /// `LinesDistancer::distance_from_lines<true>(point)`: the *signed* distance,
    /// negative inside the closed contours.
    pub fn signed_distance_from_lines(&self, point: Vec2d) -> f64 {
        if self.lines.is_empty() {
            // `squared_distance_to_indexed_lines` returns -1 for an empty tree
            // and the caller then reports infinity.
            return f64::INFINITY;
        }
        let mut best = f64::MAX;
        for line in &self.lines {
            let d = squared_distance_to_segment(line.a, line.b, point);
            if d < best {
                best = d;
            }
        }
        best.sqrt() * f64::from(self.outside(point))
    }
}

/// The `squared_distance_to_indexed_lines` leaf predicate: squared distance from
/// a point to a segment.
fn squared_distance_to_segment(a: Vec2d, b: Vec2d, p: Vec2d) -> f64 {
    let v = b - a;
    let va = p - a;
    let l2 = v.squared_norm();
    let t = if l2 == 0.0 {
        0.0
    } else {
        (va.dot(v) / l2).clamp(0.0, 1.0)
    };
    let foot = a + v * t;
    (p - foot).squared_norm()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `std::mt19937_64`-free deterministic noise: a 64-bit LCG, enough for a
    /// property test.
    struct Rng(u64);

    impl Rng {
        fn next_f64(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
        }

        /// Uniform in `[lo, hi)`, rounded to `f32` as a mesh vertex would be.
        fn next_f32(&mut self, lo: f32, hi: f32) -> f32 {
            lo + (hi - lo) * self.next_f64() as f32
        }
    }

    /// Every triangle tested directly, in the same `f64` arithmetic the tree's
    /// leaves use: the first hit with `t > 0`, ties going to the lower face id
    /// the way the recursion's strict `<` does.
    fn brute_force_first_hit(
        vertices: &[Vec3f],
        faces: &[[i32; 3]],
        origin: Vec3d,
        dir: Vec3d,
        eps: f64,
    ) -> Option<(usize, f64)> {
        let mut best: Option<(usize, f64)> = None;
        for (id, f) in faces.iter().enumerate() {
            let hit = intersect_triangle(
                origin,
                dir,
                vertices[f[0] as usize],
                vertices[f[1] as usize],
                vertices[f[2] as usize],
                eps,
            );
            if let Some((t, _, _)) = hit {
                if t > 0.0 && best.is_none_or(|(_, bt)| t < bt) {
                    best = Some((id, t));
                }
            }
        }
        best
    }

    fn random_mesh(rng: &mut Rng, faces_count: usize) -> (Vec<Vec3f>, Vec<[i32; 3]>) {
        let mut vertices = Vec::with_capacity(faces_count * 3);
        let mut faces = Vec::with_capacity(faces_count);
        for i in 0..faces_count {
            // A small triangle somewhere in a 10 mm box: small enough that a ray
            // through the box misses most of them, so the tree really prunes.
            let c = Vec3f::new(
                rng.next_f32(0.0, 10.0),
                rng.next_f32(0.0, 10.0),
                rng.next_f32(0.0, 10.0),
            );
            for _ in 0..3 {
                vertices.push(Vec3f::new(
                    c.x + rng.next_f32(-1.0, 1.0),
                    c.y + rng.next_f32(-1.0, 1.0),
                    c.z + rng.next_f32(-1.0, 1.0),
                ));
            }
            let b = (i * 3) as i32;
            faces.push([b, b + 1, b + 2]);
        }
        (vertices, faces)
    }

    /// The tree is an acceleration structure, not a different answer: its first
    /// hit has to be the one a scan over every triangle finds.
    ///
    /// This is what pins the ray arithmetic to `f64` (`VectorType::Scalar` for
    /// the seam placer's `Vec3d` queries). The leaves already widen to `f64`, so
    /// if `invdir` or `ray_box_intersect_invdir` runs in `f32` the box test is no
    /// longer a conservative bound on the `f64` leaf test, and a node holding a
    /// real hit can be pruned.
    #[test]
    fn the_tree_finds_the_same_first_hit_as_a_brute_force_scan() {
        let mut rng = Rng(0x5eed_1234_abcd_0001);
        let (vertices, faces) = random_mesh(&mut rng, 400);
        let tree = build_aabb_tree_over_indexed_triangle_set(&vertices, &faces);
        let eps = intersect_triangle_epsilon(&tree);

        let mut compared = 0usize;
        let mut with_hit = 0usize;
        for _ in 0..20000 {
            // Origins on the surface of the mesh's box, aimed back through it, so
            // the rays graze plenty of node boundaries.
            let origin = Vec3d::new(
                f64::from(rng.next_f32(-2.0, 12.0)),
                f64::from(rng.next_f32(-2.0, 12.0)),
                f64::from(rng.next_f32(-2.0, 12.0)),
            );
            let target = Vec3d::new(
                f64::from(rng.next_f32(0.0, 10.0)),
                f64::from(rng.next_f32(0.0, 10.0)),
                f64::from(rng.next_f32(0.0, 10.0)),
            );
            let dir = target - origin;
            if dir.squared_norm() < 1e-12 {
                continue;
            }
            compared += 1;

            let expected = brute_force_first_hit(&vertices, &faces, origin, dir, eps);
            let got = intersect_ray_first_hit(&vertices, &faces, &tree, origin, dir, eps);
            match (expected, got) {
                (None, None) => {}
                (Some((id, t)), Some(hit)) => {
                    with_hit += 1;
                    assert_eq!(
                        hit.id as usize, id,
                        "tree hit face {} at t={}, scan found face {id} at t={t}",
                        hit.id, hit.t
                    );
                }
                (expected, got) => panic!("scan says {expected:?}, tree says {got:?}"),
            }
        }
        assert!(compared > 19000, "only {compared} rays were usable");
        assert!(
            with_hit > 1000,
            "only {with_hit} of {compared} rays hit anything; the test is not exercising the tree"
        );

        // Random rays almost never land on the knife edge, so aim at it: a ray
        // that touches a triangle at one of its vertices touches that leaf's
        // bounding box at a corner, which is exactly where a box test of the
        // wrong precision can prune a node whose leaf does intersect. Walk the
        // direction by single float ulps either side of each such ray.
        let mut grazing = 0usize;
        for (face_id, f) in faces.iter().enumerate() {
            for corner in 0..3 {
                let target = vertices[f[corner] as usize];
                // Start well outside the mesh, on the far side of the box.
                let origin = Vec3d::new(
                    f64::from(target.x) - 13.0,
                    f64::from(target.y) - 11.0,
                    f64::from(target.z) - 7.0,
                );
                let base = Vec3f::new(
                    (f64::from(target.x) - origin.x) as f32,
                    (f64::from(target.y) - origin.y) as f32,
                    (f64::from(target.z) - origin.z) as f32,
                );
                for axis in 0..3 {
                    for step in -3i32..=3 {
                        let mut d = base;
                        d[axis] = f32::from_bits((base[axis].to_bits() as i64 + i64::from(step)) as u32);
                        let dir = Vec3d::new(f64::from(d.x), f64::from(d.y), f64::from(d.z));
                        let expected = brute_force_first_hit(&vertices, &faces, origin, dir, eps);
                        let got = intersect_ray_first_hit(&vertices, &faces, &tree, origin, dir, eps);
                        grazing += 1;
                        match (expected, got) {
                            (None, None) => {}
                            (Some((id, t)), Some(hit)) => assert_eq!(
                                hit.id as usize, id,
                                "grazing face {face_id} corner {corner} axis {axis} step {step}: tree hit face {} at t={}, scan found face {id} at t={t}",
                                hit.id, hit.t
                            ),
                            (expected, got) => panic!(
                                "grazing face {face_id} corner {corner} axis {axis} step {step}: scan says {expected:?}, tree says {got:?}"
                            ),
                        }
                    }
                }
            }
        }
        assert!(grazing > 20000, "only {grazing} grazing rays were tried");
    }

    /// `ray_box_intersect_invdir` is run with `f64` boxes and a `f64` reciprocal
    /// direction, which is not the same test as the `f32` one. The two disagree
    /// on rays that pass within a few float ulps of a box corner, and there the
    /// `f32` answer is the wrong one, because the leaf test it is supposed to
    /// bound is `f64`.
    ///
    /// The box's near-x corner sits at `x = 1`, its far-y corner at `y = 2`, so
    /// a ray from the origin grazes that corner when `tmin = 1/dx` equals
    /// `tymax = 2/dy`, i.e. when `dy = 2 dx`. Walking `dy` by single ulps across
    /// that point puts the `tmin > tymax` comparison on a knife edge.
    #[test]
    fn the_box_test_is_not_the_f32_box_test() {
        let bmin = Vec3f::new(1.0, 1.0, -1.0);
        let bmax = Vec3f::new(2.0, 2.0, 1.0);
        let origin = Vec3d::new(0.0, 0.0, 0.0);

        let in_f64 = |dir: Vec3d| {
            let inv = Vec3d::new(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
            ray_box_intersect_invdir(
                origin,
                inv,
                bmin.cast::<f64>(),
                bmax.cast::<f64>(),
                0.0,
                f64::INFINITY,
            )
        };
        // The same test as it was before wave 13: the reciprocal, and so the
        // whole comparison chain, narrowed to f32.
        let in_f32 = |dir: Vec3d| {
            let d = Vec3f::new(dir.x as f32, dir.y as f32, dir.z as f32);
            let inv = Vec3f::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
            ray_box_intersect_invdir(
                Vec3f::new(origin.x as f32, origin.y as f32, origin.z as f32).cast::<f64>(),
                inv.cast::<f64>(),
                bmin.cast::<f64>(),
                bmax.cast::<f64>(),
                0.0,
                f64::INFINITY,
            )
        };

        let mut rng = Rng(0xbeef_0000_0000_0001);
        let mut disagreements = 0usize;
        for _ in 0..4000 {
            let dx = rng.next_f32(0.25, 1.0);
            let dz = rng.next_f32(-0.05, 0.05);
            let grazing = 2.0f32 * dx;
            for step in -8i32..=8 {
                // dy, nudged `step` float ulps off the grazing value.
                let dy = f32::from_bits((grazing.to_bits() as i64 + i64::from(step)) as u32);
                let dir = Vec3d::new(f64::from(dx), f64::from(dy), f64::from(dz));
                if in_f64(dir) != in_f32(dir) {
                    disagreements += 1;
                }
            }
        }
        assert!(
            disagreements > 0,
            "no ray distinguished the f32 box test from the f64 one, so nothing              here holds the precision in place"
        );
    }
}

//! Port of deps_src/admesh/util.cpp (OrcaSlicer v2.3.2): `stl_verify_neighbors`,
//! `stl_translate`, `stl_translate_relative`, `stl_scale_versor`, `stl_rotate_x/y/z`,
//! `its_rotate_x/y/z`, `stl_get_size`, `stl_mirror_xy/yz/xz`, `get_area`,
//! `stl_calculate_volume`, `stl_repair`.

use std::f64::consts::PI;

use crate::stl::*;

/// One edge reported by [`StlFile::verify_neighbors`] (upstream prints these with
/// `stl_write_facet`): edge `edge` of facet `facet` does not match edge `neighbor_edge`
/// of facet `neighbor`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdgeMismatch {
    pub facet: u32,
    pub edge: usize,
    pub neighbor: i32,
    /// `vnot + 1` as printed upstream.
    pub neighbor_edge: i32,
}

/// `rotate_point_2d`: rotation in double, results cast back to float.
#[inline]
fn rotate_point_2d(x: &mut f32, y: &mut f32, c: f64, s: f64) {
    let xold = *x as f64;
    let yold = *y as f64;
    *x = (c * xold - s * yold) as f32;
    *y = (s * xold + c * yold) as f32;
}

/// `(angle / 180.0) * M_PI` with `float angle` promoted to double.
#[inline]
fn radians(angle: f32) -> (f64, f64) {
    let radian_angle = (angle as f64 / 180.0) * PI;
    (radian_angle.cos(), radian_angle.sin())
}

/// `get_area(facet)`: signed area, computed from the double-precision sum of the three
/// edge cross products projected on the (float) unit normal. Cast to double before
/// calculating the cross product because large coordinates can result in overflowing
/// product (bad area is responsible for bad volume and bad facets reversal).
pub fn get_area(facet: &Facet) -> f32 {
    let mut cross = [[0f64; 3]; 3];
    for (i, c) in cross.iter_mut().enumerate() {
        let a = facet.vertex[i].to_f64();
        let b = facet.vertex[(i + 1) % 3].to_f64();
        c[0] = a[1] * b[2] - a[2] * b[1];
        c[1] = a[2] * b[0] - a[0] * b[2];
        c[2] = a[0] * b[1] - a[1] * b[0];
    }
    let sum = Normal::new(
        (cross[0][0] + cross[1][0] + cross[2][0]) as f32,
        (cross[0][1] + cross[1][1] + cross[2][1]) as f32,
        (cross[0][2] + cross[1][2] + cross[2][2]) as f32,
    );
    // This should already be done. But just in case, let's do it again.
    let mut n = stl_calculate_normal(facet);
    stl_normalize_vector(&mut n);
    0.5f32 * n.dot(sum)
}

/// Options of `stl_repair`. `Default` is the admesh command line default: fix everything,
/// two nearby iterations with tolerance = `shortest_edge` and increment =
/// `bounding_diameter / 10000`.
#[derive(Clone, Debug, PartialEq)]
pub struct RepairOptions {
    pub fixall: bool,
    pub exact: bool,
    /// `tolerance_flag` + `tolerance`: `None` uses `stats.shortest_edge`.
    pub tolerance: Option<f32>,
    /// `increment_flag` + `increment`: `None` uses `stats.bounding_diameter / 10000`.
    pub increment: Option<f32>,
    pub nearby: bool,
    pub iterations: i32,
    pub remove_unconnected: bool,
    pub fill_holes: bool,
    pub normal_directions: bool,
    pub normal_values: bool,
    pub reverse_all: bool,
    /// Print progress lines to stdout like the admesh CLI.
    pub verbose: bool,
}

impl Default for RepairOptions {
    fn default() -> Self {
        RepairOptions {
            fixall: true,
            exact: false,
            tolerance: None,
            increment: None,
            nearby: false,
            iterations: 2,
            remove_unconnected: false,
            fill_holes: false,
            normal_directions: false,
            normal_values: false,
            reverse_all: false,
            verbose: false,
        }
    }
}

impl StlFile {
    /// `stl_verify_neighbors`: recount `stats.backwards_edges` and report every connected
    /// edge whose end points do not coincide with the neighbor's.
    pub fn verify_neighbors(&mut self) -> Vec<EdgeMismatch> {
        let mut mismatches = Vec::new();
        self.stats.backwards_edges = 0;
        for i in 0..self.stats.number_of_facets {
            for j in 0..3usize {
                let fi = i as usize;
                let p1 = self.facet_start[fi].vertex[j];
                let p2 = self.facet_start[fi].vertex[(j + 1) % 3];
                let neighbor = self.neighbors_start[fi].neighbor[j];
                if neighbor == -1 {
                    continue; // this edge has no neighbor... Continue.
                }
                let vnot = self.neighbors_start[fi].which_vertex_not[j] as i32;
                let nf = &self.facet_start[neighbor as usize];
                let (q1, q2) = if vnot < 3 {
                    (
                        nf.vertex[((vnot + 2) % 3) as usize],
                        nf.vertex[((vnot + 1) % 3) as usize],
                    )
                } else {
                    self.stats.backwards_edges += 1;
                    (
                        nf.vertex[((vnot + 1) % 3) as usize],
                        nf.vertex[((vnot + 2) % 3) as usize],
                    )
                };
                if p1 != q1 || p2 != q2 {
                    // These edges should match but they don't.
                    mismatches.push(EdgeMismatch {
                        facet: i,
                        edge: j,
                        neighbor,
                        neighbor_edge: vnot + 1,
                    });
                }
            }
        }
        mismatches
    }

    /// `stl_translate(stl, x, y, z)`: move the mesh so that its minimum corner is `(x, y, z)`.
    pub fn translate(&mut self, x: f32, y: f32, z: f32) {
        let new_min = Vertex::new(x, y, z);
        let shift = new_min - self.stats.min;
        for i in 0..self.stats.number_of_facets as usize {
            for v in &mut self.facet_start[i].vertex {
                *v += shift;
            }
        }
        self.stats.min = new_min;
        self.stats.max += shift;
    }

    /// `stl_translate_relative`: translate by `(x, y, z)` from wherever it is currently.
    pub fn translate_relative(&mut self, x: f32, y: f32, z: f32) {
        let shift = Vertex::new(x, y, z);
        for i in 0..self.stats.number_of_facets as usize {
            for v in &mut self.facet_start[i].vertex {
                *v += shift;
            }
        }
        self.stats.min += shift;
        self.stats.max += shift;
    }

    /// `stl_scale_versor`: component-wise scale of the mesh, extents, size and volume.
    pub fn scale_versor(&mut self, versor: Vertex) {
        // Scale extents.
        self.stats.min = self.stats.min.cwise_mul(versor);
        self.stats.max = self.stats.max.cwise_mul(versor);
        // Scale size.
        self.stats.size = self.stats.size.cwise_mul(versor);
        // Scale volume.
        if self.stats.volume > 0.0 {
            self.stats.volume *= versor.x * versor.y * versor.z;
        }
        // Scale the mesh.
        for i in 0..self.stats.number_of_facets as usize {
            for v in &mut self.facet_start[i].vertex {
                *v = v.cwise_mul(versor);
            }
        }
    }

    /// `stl_scale(stl, factor)`.
    pub fn scale(&mut self, factor: f32) {
        self.scale_versor(Vertex::new(factor, factor, factor));
    }

    /// The `calculate_normals` helper of util.cpp.
    fn calculate_normals(&mut self) {
        for i in 0..self.stats.number_of_facets as usize {
            let f = &mut self.facet_start[i];
            let mut normal = stl_calculate_normal(f);
            stl_normalize_vector(&mut normal);
            f.normal = normal;
        }
    }

    /// `stl_rotate_x(stl, angle)`, degrees.
    pub fn rotate_x(&mut self, angle: f32) {
        let (c, s) = radians(angle);
        for i in 0..self.stats.number_of_facets as usize {
            for v in &mut self.facet_start[i].vertex {
                let Vertex { y, z, .. } = v;
                rotate_point_2d(y, z, c, s);
            }
        }
        self.get_size();
        self.calculate_normals();
    }

    /// `stl_rotate_y(stl, angle)`, degrees.
    pub fn rotate_y(&mut self, angle: f32) {
        let (c, s) = radians(angle);
        for i in 0..self.stats.number_of_facets as usize {
            for v in &mut self.facet_start[i].vertex {
                let Vertex { x, z, .. } = v;
                rotate_point_2d(z, x, c, s);
            }
        }
        self.get_size();
        self.calculate_normals();
    }

    /// `stl_rotate_z(stl, angle)`, degrees.
    pub fn rotate_z(&mut self, angle: f32) {
        let (c, s) = radians(angle);
        for i in 0..self.stats.number_of_facets as usize {
            for v in &mut self.facet_start[i].vertex {
                let Vertex { x, y, .. } = v;
                rotate_point_2d(x, y, c, s);
            }
        }
        self.get_size();
        self.calculate_normals();
    }

    /// `stl_get_size`: recompute min/max/size/bounding_diameter from the facets.
    pub fn get_size(&mut self) {
        if self.stats.number_of_facets == 0 {
            return;
        }
        self.stats.min = self.facet_start[0].vertex[0];
        self.stats.max = self.stats.min;
        for i in 0..self.stats.number_of_facets as usize {
            let face = &self.facet_start[i];
            for v in &face.vertex {
                self.stats.min = self.stats.min.cwise_min(*v);
                self.stats.max = self.stats.max.cwise_max(*v);
            }
        }
        self.stats.size = self.stats.max - self.stats.min;
        self.stats.bounding_diameter = self.stats.size.norm();
    }

    fn mirror_axis(&mut self, axis: usize) {
        for i in 0..self.stats.number_of_facets as usize {
            for v in &mut self.facet_start[i].vertex {
                v[axis] = -v[axis];
            }
        }
        // `float temp_size = min(axis); min(axis) = max(axis); max(axis) = temp_size;`
        std::mem::swap(&mut self.stats.min[axis], &mut self.stats.max[axis]);
        self.stats.min[axis] = -self.stats.min[axis];
        self.stats.max[axis] = -self.stats.max[axis];
        self.reverse_all_facets();
        self.stats.facets_reversed -= self.stats.number_of_facets as i32; // for not altering stats
    }

    /// `stl_mirror_xy`: mirror across the XY plane (negate Z).
    pub fn mirror_xy(&mut self) {
        self.mirror_axis(2);
    }

    /// `stl_mirror_yz`: mirror across the YZ plane (negate X).
    pub fn mirror_yz(&mut self) {
        self.mirror_axis(0);
    }

    /// `stl_mirror_xz`: mirror across the XZ plane (negate Y).
    pub fn mirror_xz(&mut self) {
        self.mirror_axis(1);
    }

    /// The `get_volume` helper: signed volume relative to the first vertex of facet 0.
    /// Upstream reads `facet_start[0]` unconditionally; an empty mesh yields `0` here.
    fn get_volume(&self) -> f32 {
        if self.stats.number_of_facets == 0 {
            return 0.0;
        }
        // Choose a point, any point as the reference.
        let p0 = self.facet_start[0].vertex[0];
        let mut volume = 0f32;
        for i in 0..self.stats.number_of_facets as usize {
            let f = &self.facet_start[i];
            // Do dot product to get distance from point to plane.
            let height = f.normal.dot(f.vertex[0] - p0);
            let area = get_area(f);
            volume += (area * height) / 3.0f32;
        }
        volume
    }

    /// `stl_calculate_volume`: sets `stats.volume`, reversing all facets if it is negative.
    pub fn calculate_volume(&mut self) {
        self.stats.volume = self.get_volume();
        if self.stats.volume < 0.0 {
            self.reverse_all_facets();
            self.stats.volume = -self.stats.volume;
        }
    }

    /// `stl_repair`: the full admesh repair orchestration.
    pub fn repair(&mut self, opts: &RepairOptions) {
        let verbose = opts.verbose;
        let mut exact_flag = opts.exact;
        let mut tolerance = opts.tolerance.unwrap_or(0.0);
        let mut increment = opts.increment.unwrap_or(0.0);

        if opts.exact
            || opts.fixall
            || opts.nearby
            || opts.remove_unconnected
            || opts.fill_holes
            || opts.normal_directions
        {
            if verbose {
                println!("Checking exact...");
            }
            exact_flag = true;
            self.check_facets_exact();
            self.stats.facets_w_1_bad_edge =
                self.stats.connected_facets_2_edge - self.stats.connected_facets_3_edge;
            self.stats.facets_w_2_bad_edge =
                self.stats.connected_facets_1_edge - self.stats.connected_facets_2_edge;
            self.stats.facets_w_3_bad_edge =
                self.stats.number_of_facets as i32 - self.stats.connected_facets_1_edge;
        }

        if opts.nearby || opts.fixall {
            if opts.tolerance.is_none() {
                tolerance = self.stats.shortest_edge;
            }
            if opts.increment.is_none() {
                increment = (self.stats.bounding_diameter as f64 / 10000.0) as f32;
            }
        }

        if self.stats.connected_facets_3_edge < self.stats.number_of_facets as i32 {
            let mut last_edges_fixed = 0;
            for i in 0..opts.iterations {
                if self.stats.connected_facets_3_edge < self.stats.number_of_facets as i32 {
                    if verbose {
                        print!(
                            "Checking nearby. Tolerance= {} Iteration={} of {}...",
                            format_c_f(tolerance as f64),
                            i + 1,
                            opts.iterations
                        );
                    }
                    self.check_facets_nearby(tolerance);
                    if verbose {
                        println!("  Fixed {} edges.", self.stats.edges_fixed - last_edges_fixed);
                    }
                    last_edges_fixed = self.stats.edges_fixed;
                    tolerance += increment;
                } else {
                    if verbose {
                        println!("All facets connected.  No further nearby check necessary.");
                    }
                    break;
                }
            }
        } else if verbose {
            println!("All facets connected.  No nearby check necessary.");
        }

        if opts.remove_unconnected || opts.fixall || opts.fill_holes {
            if self.stats.connected_facets_3_edge < self.stats.number_of_facets as i32 {
                if verbose {
                    println!("Removing unconnected facets...");
                }
                self.remove_unconnected_facets();
            } else if verbose {
                println!("No unconnected need to be removed.");
            }
        }

        if opts.fill_holes || opts.fixall {
            if self.stats.connected_facets_3_edge < self.stats.number_of_facets as i32 {
                if verbose {
                    println!("Filling holes...");
                }
                self.fill_holes();
            } else if verbose {
                println!("No holes need to be filled.");
            }
        }

        if opts.reverse_all {
            if verbose {
                println!("Reversing all facets...");
            }
            self.reverse_all_facets();
        }

        if opts.normal_directions || opts.fixall {
            if verbose {
                println!("Checking normal directions...");
            }
            self.fix_normal_directions();
        }

        if opts.normal_values || opts.fixall {
            if verbose {
                println!("Checking normal values...");
            }
            self.fix_normal_values();
        }

        // Always calculate the volume. It shouldn't take too long.
        if verbose {
            println!("Calculating volume...");
        }
        self.calculate_volume();

        if exact_flag {
            if verbose {
                println!("Verifying neighbors...");
            }
            self.verify_neighbors();
        }
    }
}

impl IndexedTriangleSet {
    /// `its_rotate_x(its, angle)`, degrees.
    pub fn rotate_x(&mut self, angle: f32) {
        let (c, s) = radians(angle);
        for v in &mut self.vertices {
            let Vertex { y, z, .. } = v;
            rotate_point_2d(y, z, c, s);
        }
    }

    /// `its_rotate_y(its, angle)`, degrees.
    pub fn rotate_y(&mut self, angle: f32) {
        let (c, s) = radians(angle);
        for v in &mut self.vertices {
            let Vertex { x, z, .. } = v;
            rotate_point_2d(z, x, c, s);
        }
    }

    /// `its_rotate_z(its, angle)`, degrees.
    pub fn rotate_z(&mut self, angle: f32) {
        let (c, s) = radians(angle);
        for v in &mut self.vertices {
            let Vertex { x, y, .. } = v;
            rotate_point_2d(x, y, c, s);
        }
    }
}

//! Port of deps_src/admesh/shared.cpp (OrcaSlicer v2.3.2): `stl_generate_shared_vertices`,
//! `its_write_off`, `its_write_vrml`, `its_write_obj`, `stl_validate`.

use std::io::{self, BufWriter, Write};
use std::path::Path;

use crate::stl::*;
use crate::AdmeshError;

impl StlFile {
    /// `stl_generate_shared_vertices(stl, its)`: build an indexed triangle set by walking
    /// the fan around every facet vertex through the neighbor table. `its.properties` is
    /// left untouched (upstream does not resize it here).
    pub fn generate_shared_vertices_into(&self, its: &mut IndexedTriangleSet) {
        let n = self.stats.number_of_facets as usize;
        // 3 indices to vertex per face
        its.indices.clear();
        its.indices.resize(n, [-1, -1, -1]);
        // Shared vertices (3D coordinates)
        its.vertices.clear();
        its.vertices.reserve(n / 2);

        // A degenerate mesh may contain loops: Traversing a fan will end up in an endless loop
        // while never reaching the starting face. To avoid these endless loops, traversed faces at
        // each fan traversal are marked with a unique fan_traversal_stamp.
        let mut fan_traversal_stamp: u32 = 0;
        let mut fan_traversal_facet_visited = vec![0u32; n];

        for facet_idx in 0..n {
            for j in 0..3usize {
                if its.indices[facet_idx][j] != -1 {
                    // Shared vertex was already assigned.
                    continue;
                }
                // Create a new shared vertex.
                its.vertices.push(self.facet_start[facet_idx].vertex[j]);
                // Traverse the fan around the j-th vertex of the i-th face, assign the newly created
                // shared vertex index to all the neighboring triangles in the triangle fan.
                let mut facet_in_fan_idx = facet_idx as i32;
                let mut edge_direction = false;
                let mut traversal_reversed = false;
                let mut vnot = ((j + 2) % 3) as i32;
                fan_traversal_stamp += 1;
                loop {
                    // Next edge on facet_in_fan_idx to be traversed. The edge is indexed by its
                    // starting vertex index.
                    let next_edge;
                    // Vertex index in facet_in_fan_idx, which is being pivoted around, and which is
                    // being assigned a new shared vertex.
                    let pivot_vertex;
                    if vnot > 2 {
                        // The edge of facet_in_fan_idx opposite to vnot is equally oriented, therefore
                        // the neighboring facet is flipped.
                        if !edge_direction {
                            pivot_vertex = (vnot + 2) % 3;
                            next_edge = pivot_vertex;
                        } else {
                            pivot_vertex = (vnot + 1) % 3;
                            next_edge = vnot % 3;
                        }
                        edge_direction = !edge_direction;
                    } else {
                        // The neighboring facet is correctly oriented.
                        if !edge_direction {
                            pivot_vertex = (vnot + 1) % 3;
                            next_edge = vnot;
                        } else {
                            pivot_vertex = (vnot + 2) % 3;
                            next_edge = pivot_vertex;
                        }
                    }
                    let fif = facet_in_fan_idx as usize;
                    its.indices[fif][pivot_vertex as usize] = (its.vertices.len() - 1) as i32;
                    fan_traversal_facet_visited[fif] = fan_traversal_stamp;

                    // next_edge is an index of the starting vertex of the edge, not an index of the
                    // opposite vertex to the edge!
                    let next_facet = self.neighbors_start[fif].neighbor[next_edge as usize];
                    if next_facet == -1 {
                        // No neighbor going in the current direction.
                        if traversal_reversed {
                            // Went to one limit, then turned back and reached the other limit. Quit the fan traversal.
                            break;
                        } else {
                            // Reached the first limit. Now try to reverse and traverse up to the other limit.
                            edge_direction = true;
                            vnot = ((j + 1) % 3) as i32;
                            traversal_reversed = true;
                            facet_in_fan_idx = facet_idx as i32;
                        }
                    } else if next_facet == facet_idx as i32 {
                        // Traversed a closed fan all around.
                        break;
                    } else if next_facet >= n as i32 {
                        // The mesh is not valid!
                        break;
                    } else if fan_traversal_facet_visited[next_facet as usize] == fan_traversal_stamp {
                        // Traversed a closed fan all around, but did not reach the starting face.
                        // This indicates an invalid geometry (non-manifold).
                        break;
                    } else {
                        // Continue traversal.
                        vnot = self.neighbors_start[fif].which_vertex_not[next_edge as usize] as i32;
                        facet_in_fan_idx = next_facet;
                    }
                }
            }
        }
    }

    /// `stl_generate_shared_vertices` returning a fresh set.
    pub fn generate_shared_vertices(&self) -> IndexedTriangleSet {
        let mut its = IndexedTriangleSet::default();
        self.generate_shared_vertices_into(&mut its);
        its
    }

    /// `stl_validate(stl)`: structural validity without shared vertices.
    pub fn validate(&self) -> bool {
        self.validate_with(None)
    }

    /// `stl_validate(stl, its)`: the checks upstream performs with `assert` (release) and
    /// under `_DEBUG` (neighbor consistency), all returned as a boolean instead.
    pub fn validate_with(&self, its: Option<&IndexedTriangleSet>) -> bool {
        let n = self.stats.number_of_facets as usize;
        if self.facet_start.is_empty()
            || self.facet_start.len() != n
            || self.neighbors_start.len() != n
            || self.neighbors_start.is_empty()
            || n == 0
        {
            return false;
        }
        if let Some(its) = its {
            if its.indices.is_empty() != its.vertices.is_empty() {
                return false;
            }
            if !its.vertices.is_empty() && its.indices.len() != n {
                return false;
            }
        }
        let vertices_of = |i: usize| its.filter(|s| !s.indices.is_empty()).map(|s| s.indices[i]);
        // Verify validity of neighborship data.
        for facet_idx in 0..n {
            let nbr = &self.neighbors_start[facet_idx];
            let vertices = vertices_of(facet_idx);
            for nbr_idx in 0..3usize {
                let nbr_face = nbr.neighbor[nbr_idx];
                if nbr_face >= n as i32 {
                    return false;
                }
                if nbr_face != -1 {
                    let nbr_vnot = nbr.which_vertex_not[nbr_idx] as i32;
                    if !(0..6).contains(&nbr_vnot) {
                        return false;
                    }
                    let back = &self.neighbors_start[nbr_face as usize];
                    // Neighbor of the neighbor is the original face.
                    if back.neighbor[((nbr_vnot + 1) % 3) as usize] != facet_idx as i32 {
                        return false;
                    }
                    let vnot_back = back.which_vertex_not[((nbr_vnot + 1) % 3) as usize] as i32;
                    if !(0..6).contains(&vnot_back) {
                        return false;
                    }
                    if (nbr_vnot < 3) != (vnot_back < 3) {
                        return false;
                    }
                    if vnot_back % 3 != ((nbr_idx + 2) % 3) as i32 {
                        return false;
                    }
                    if let (Some(vertices), Some(its)) = (vertices, its) {
                        // Has shared vertices.
                        let other = its.indices[nbr_face as usize];
                        let ok = if nbr_vnot < 3 {
                            // Faces facet_idx and nbr_face share two vertices across the common edge.
                            // Faces are correctly oriented.
                            other[((nbr_vnot + 1) % 3) as usize] == vertices[(nbr_idx + 1) % 3]
                                && other[((nbr_vnot + 2) % 3) as usize] == vertices[nbr_idx]
                        } else {
                            // Faces are incorrectly oriented, one of them is flipped.
                            other[((nbr_vnot + 2) % 3) as usize] == vertices[(nbr_idx + 1) % 3]
                                && other[((nbr_vnot + 1) % 3) as usize] == vertices[nbr_idx]
                        };
                        if !ok {
                            return false;
                        }
                    }
                }
            }
        }
        true
    }
}

impl IndexedTriangleSet {
    /// `its_write_off(its, file)`.
    pub fn write_off(&self, path: impl AsRef<Path>) -> Result<(), AdmeshError> {
        let mut w = BufWriter::new(std::fs::File::create(path)?);
        self.write_off_to(&mut w)?;
        w.flush()?;
        Ok(())
    }

    /// Body of `its_write_off`.
    pub fn write_off_to(&self, w: &mut impl Write) -> io::Result<()> {
        writeln!(w, "OFF")?;
        writeln!(
            w,
            "{} {} 0",
            self.vertices.len() as i32,
            self.indices.len() as i32
        )?;
        for v in &self.vertices {
            writeln!(
                w,
                "\t{} {} {}",
                format_c_f(v.x as f64),
                format_c_f(v.y as f64),
                format_c_f(v.z as f64)
            )?;
        }
        for i in &self.indices {
            writeln!(w, "\t3 {} {} {}", i[0], i[1], i[2])?;
        }
        Ok(())
    }

    /// `its_write_vrml(its, file)`.
    pub fn write_vrml(&self, path: impl AsRef<Path>) -> Result<(), AdmeshError> {
        let mut w = BufWriter::new(std::fs::File::create(path)?);
        self.write_vrml_to(&mut w)?;
        w.flush()?;
        Ok(())
    }

    /// Body of `its_write_vrml`. Upstream indexes `vertices[0]` / `indices[0]` unconditionally;
    /// an empty set writes the framing only here.
    pub fn write_vrml_to(&self, w: &mut impl Write) -> io::Result<()> {
        write!(w, "#VRML V1.0 ascii\n\n")?;
        writeln!(w, "Separator {{")?;
        writeln!(w, "\tDEF STLShape ShapeHints {{")?;
        writeln!(w, "\t\tvertexOrdering COUNTERCLOCKWISE")?;
        writeln!(w, "\t\tfaceType CONVEX")?;
        writeln!(w, "\t\tshapeType SOLID")?;
        writeln!(w, "\t\tcreaseAngle 0.0")?;
        writeln!(w, "\t}}")?;
        writeln!(w, "\tDEF STLModel Separator {{")?;
        writeln!(w, "\t\tDEF STLColor Material {{")?;
        writeln!(w, "\t\t\temissiveColor 0.700000 0.700000 0.000000")?;
        writeln!(w, "\t\t}}")?;
        writeln!(w, "\t\tDEF STLVertices Coordinate3 {{")?;
        writeln!(w, "\t\t\tpoint [")?;
        if let Some((last, head)) = self.vertices.split_last() {
            for v in head {
                writeln!(
                    w,
                    "\t\t\t\t{} {} {},",
                    format_c_f(v.x as f64),
                    format_c_f(v.y as f64),
                    format_c_f(v.z as f64)
                )?;
            }
            writeln!(
                w,
                "\t\t\t\t{} {} {}]",
                format_c_f(last.x as f64),
                format_c_f(last.y as f64),
                format_c_f(last.z as f64)
            )?;
        }
        writeln!(w, "\t\t}}")?;
        writeln!(w, "\t\tDEF STLTriangles IndexedFaceSet {{")?;
        writeln!(w, "\t\t\tcoordIndex [")?;
        if let Some((last, head)) = self.indices.split_last() {
            for i in head {
                writeln!(w, "\t\t\t\t{}, {}, {}, -1,", i[0], i[1], i[2])?;
            }
            writeln!(w, "\t\t\t\t{}, {}, {}, -1]", last[0], last[1], last[2])?;
        }
        writeln!(w, "\t\t}}")?;
        writeln!(w, "\t}}")?;
        writeln!(w, "}}")?;
        Ok(())
    }

    /// `its_write_obj(its, file)`.
    pub fn write_obj(&self, path: impl AsRef<Path>) -> Result<(), AdmeshError> {
        let mut w = BufWriter::new(std::fs::File::create(path)?);
        self.write_obj_to(&mut w)?;
        w.flush()?;
        Ok(())
    }

    /// Body of `its_write_obj`: `v x y z` (six decimals) and 1-based `f a b c`.
    pub fn write_obj_to(&self, w: &mut impl Write) -> io::Result<()> {
        for v in &self.vertices {
            writeln!(
                w,
                "v {} {} {}",
                format_c_f(v.x as f64),
                format_c_f(v.y as f64),
                format_c_f(v.z as f64)
            )?;
        }
        for i in &self.indices {
            writeln!(w, "f {} {} {}", i[0] + 1, i[1] + 1, i[2] + 1)?;
        }
        Ok(())
    }
}

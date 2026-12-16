//! Port of deps_src/admesh/normals.cpp (OrcaSlicer v2.3.2): `reverse_facet`,
//! `check_normal_vector`, `stl_fix_normal_directions`, `stl_fix_normal_values`,
//! `stl_reverse_all_facets`.

use crate::stl::*;

/// `reverse_facet`: swap vertices 0 and 1 of a facet and patch the neighbor bookkeeping.
pub(crate) fn reverse_facet(stl: &mut StlFile, facet_num: i32) {
    stl.stats.facets_reversed += 1;
    let f = facet_num as usize;

    let neighbor = stl.neighbors_start[f].neighbor;
    let vnot = [
        stl.neighbors_start[f].which_vertex_not[0] as i32,
        stl.neighbors_start[f].which_vertex_not[1] as i32,
        stl.neighbors_start[f].which_vertex_not[2] as i32,
    ];

    // reverse the facet
    stl.facet_start[f].vertex.swap(0, 1);

    // fix the vnots of the neighboring facets
    for (k, add) in [(0usize, 3i32), (1, 4), (2, 2)] {
        if neighbor[k] != -1 {
            let n = neighbor[k] as usize;
            let slot = ((vnot[k] + 1) % 3) as usize;
            let v = stl.neighbors_start[n].which_vertex_not[slot] as i32;
            stl.neighbors_start[n].which_vertex_not[slot] = ((v + add) % 6) as i8;
        }
    }

    // swap the neighbors of the facet that is being reversed
    stl.neighbors_start[f].neighbor[1] = neighbor[2];
    stl.neighbors_start[f].neighbor[2] = neighbor[1];

    // swap the vnots of the facet that is being reversed
    stl.neighbors_start[f].which_vertex_not[1] = vnot[2] as i8;
    stl.neighbors_start[f].which_vertex_not[2] = vnot[1] as i8;

    // reverse the values of the vnots of the facet that is being reversed
    for k in 0..3 {
        let v = stl.neighbors_start[f].which_vertex_not[k] as i32;
        stl.neighbors_start[f].which_vertex_not[k] = ((v + 3) % 6) as i8;
    }
}

/// `check_normal_vector`: returns true if the normal was flipped (i.e. the stored normal
/// points backwards with respect to the vertex winding).
pub(crate) fn check_normal_vector(stl: &mut StlFile, facet_num: i32, normal_fix_flag: bool) -> bool {
    let facet = &mut stl.facet_start[facet_num as usize];
    let mut normal = stl_calculate_normal(facet);
    stl_normalize_vector(&mut normal);
    let eps = 0.001f32;
    let within = |d: Normal| d.x < eps && d.y < eps && d.z < eps;

    let normal_dif = (normal - facet.normal).cwise_abs();
    if within(normal_dif) {
        // Normal is within tolerance. It is not really necessary to change the values here, but
        // just for consistency, I will.
        facet.normal = normal;
        return false;
    }

    let mut test_norm = facet.normal;
    stl_normalize_vector(&mut test_norm);
    let normal_dif = (normal - test_norm).cwise_abs();
    if within(normal_dif) {
        // The normal is not within tolerance, but direction is OK.
        if normal_fix_flag {
            facet.normal = normal;
            stl.stats.normals_fixed += 1;
        }
        return false;
    }

    test_norm *= -1.0;
    let normal_dif = (normal - test_norm).cwise_abs();
    if within(normal_dif) {
        // The normal is not within tolerance and backwards.
        if normal_fix_flag {
            facet.normal = normal;
            stl.stats.normals_fixed += 1;
        }
        return true;
    }

    if normal_fix_flag {
        facet.normal = normal;
        stl.stats.normals_fixed += 1;
    }
    // Status is unknown.
    false
}

impl StlFile {
    /// `stl_fix_normal_directions`: flood-fill each connected patch from facet 0, flipping
    /// facets whose winding disagrees with an already visited neighbor; counts
    /// `stats.number_of_parts`. If a flip would touch an already fixed facet, all flips of
    /// this run are reverted and the pass stops.
    pub fn fix_normal_directions(&mut self) {
        // This may happen for malformed models
        if self.stats.number_of_facets == 0 {
            return;
        }
        let n = self.stats.number_of_facets as usize;

        // Linked list of facets to visit; upstream pushes at the head and pops from the head
        // (LIFO), which a Vec reproduces.
        let mut list: Vec<i32> = Vec::new();
        // List that keeps track of already fixed facets.
        let mut norm_sw = vec![0u8; n];
        // List that keeps track of reversed facets.
        let mut reversed_ids: Vec<i32> = Vec::with_capacity(n);

        let mut facet_num: i32 = 0;
        // If normal vector is not within tolerance and backwards:
        // Arbitrarily starts at face 0. If this one is wrong, we're screwed. Thankfully, the chances
        // of it being wrong randomly are low if most of the triangles are right:
        if check_normal_vector(self, 0, false) {
            reverse_facet(self, 0);
            reversed_ids.push(0);
        }

        // Say that we've fixed this facet:
        norm_sw[facet_num as usize] = 1;
        let mut checked = 1i32;

        loop {
            // Add neighbors_to_list. Add unconnected neighbors to the list.
            let mut force_exit = false;
            for j in 0..3usize {
                let f = facet_num as usize;
                // Reverse the neighboring facets if necessary.
                if self.neighbors_start[f].which_vertex_not[j] > 2 {
                    // If the facet has a neighbor that is -1, it means that edge isn't shared by another facet
                    let nb = self.neighbors_start[f].neighbor[j];
                    if nb != -1 {
                        if norm_sw[nb as usize] == 1 {
                            // trying to modify a facet already marked as fixed, revert all changes made
                            // until now and exit (fixes: #716, #574, #413, #269, #262, #259, #230, #228, #206)
                            for id in (0..reversed_ids.len()).rev() {
                                let r = reversed_ids[id];
                                reverse_facet(self, r);
                            }
                            force_exit = true;
                            break;
                        }
                        reverse_facet(self, nb);
                        reversed_ids.push(nb);
                    }
                }
                // If this edge of the facet is connected:
                let nb = self.neighbors_start[f].neighbor[j];
                if nb != -1 {
                    // If we haven't fixed this facet yet, add it to the list:
                    if norm_sw[nb as usize] != 1 {
                        // Add node to beginning of list.
                        list.push(nb);
                    }
                }
            }
            // an error occurred, quit the for loop and exit
            if force_exit {
                break;
            }

            // Get next facet to fix from top of list.
            if let Some(next) = list.pop() {
                facet_num = next;
                debug_assert!((facet_num as u32) < self.stats.number_of_facets);
                if norm_sw[facet_num as usize] != 1 {
                    // If facet is in list multiple times
                    norm_sw[facet_num as usize] = 1; // Record this one as being fixed.
                    checked += 1;
                }
            } else {
                // If we ran out of facets to fix: All of the facets in this part have been fixed.
                self.stats.number_of_parts += 1;
                if checked >= self.stats.number_of_facets as i32 {
                    // All of the facets have been checked. Bail out.
                    break;
                }
                // There is another part here. Find it and continue.
                for i in 0..n {
                    if norm_sw[i] == 0 {
                        // This is the first facet of the next part.
                        facet_num = i as i32;
                        if check_normal_vector(self, i as i32, false) {
                            reverse_facet(self, i as i32);
                            reversed_ids.push(i as i32);
                        }
                        norm_sw[facet_num as usize] = 1;
                        checked += 1;
                        break;
                    }
                }
            }
        }
    }

    /// `stl_fix_normal_values`: recompute every normal from the vertex winding.
    pub fn fix_normal_values(&mut self) {
        for i in 0..self.stats.number_of_facets {
            check_normal_vector(self, i as i32, true);
        }
    }

    /// `stl_reverse_all_facets`: flip every facet and recompute its normal.
    pub fn reverse_all_facets(&mut self) {
        for i in 0..self.stats.number_of_facets {
            reverse_facet(self, i as i32);
            let f = &mut self.facet_start[i as usize];
            let mut normal = stl_calculate_normal(f);
            stl_normalize_vector(&mut normal);
            f.normal = normal;
        }
    }
}

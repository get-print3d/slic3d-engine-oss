//! Port of libslic3r/GCode/ToolOrderUtils.{hpp,cpp} (OrcaSlicer v2.3.2):
//! the filament-change cost / ordering search that [`super::tool_ordering`]
//! drives.
//!
//! Given a flush-volume matrix (`wipe_volumes[from][to]` = mm^3 of filament
//! purged when switching from one filament to another) and the set of filaments
//! each layer needs, this finds the per-layer visiting order that minimises the
//! total purge. It is the shortest-Hamiltonian-path problem, solved exactly by
//! bitmask DP for up to 20 filaments and greedily above that, with an optional
//! one-layer lookahead ("forcast") that brute-forces the permutations of this
//! and the next layer.
//!
//! Not ported: the four network-flow solvers `MaxFlowSolver`,
//! `GeneralMinCostSolver`, `MinFlushFlowSolver` and `MatchModeGroupSolver`,
//! plus the shared `MinCostMaxFlow` SPFA machinery. Those solve the *filament
//! grouping* problem -- which filament goes into which nozzle of a dual-nozzle
//! machine -- and are reached only from
//! `ToolOrdering::get_recommended_filament_maps`, which is not on the
//! single-nozzle path this port targets. [`reorder_filaments_for_minimum_flush_volume`]
//! takes the grouping as an input (`filament_maps`) exactly as upstream does.

use std::collections::HashMap;

/// `FlushMatrix`: `[from][to]` purge volume in mm^3.
pub type FlushMatrix = Vec<Vec<f32>>;

/// `solve_extruder_order_with_greedy(wipe_volumes, curr_layer_extruders,
/// start_extruder_id, min_cost)`: repeatedly take the cheapest unvisited
/// filament. Used above 20 filaments, where the exact DP would need 2^n states.
///
/// Quirk preserved: `target_cost` is an `int`, not a float, and the flush
/// volume is compared against it (and assigned to it) with an implicit
/// float->int truncation. Sub-1 mm^3 differences are therefore invisible to the
/// greedy solver. The `|| ... == target_cost && prev_filament == curr_layer_extruders[k]`
/// tie-break can never fire on the first iteration of the `k` loop because
/// `target_cost` starts at `INT_MAX`.
pub fn solve_extruder_order_with_greedy(
    wipe_volumes: &[Vec<f32>],
    curr_layer_extruders: &[u32],
    start_extruder_id: Option<u32>,
    min_cost: Option<&mut f32>,
) -> Vec<u32> {
    let mut cost = 0.0f32;
    let mut best_seq: Vec<u32> = Vec::new();
    let mut is_visited = vec![false; curr_layer_extruders.len()];
    let mut prev_filament = start_extruder_id;
    let mut idx = curr_layer_extruders.len() as i64;
    while idx > 0 {
        if prev_filament.is_none() {
            let i = is_visited
                .iter()
                .position(|&v| !v)
                .expect("an unvisited filament exists while idx > 0");
            prev_filament = Some(curr_layer_extruders[i]);
        }
        let prev = prev_filament.expect("just filled in");
        let mut target_idx: i64 = -1;
        let mut target_cost: i32 = i32::MAX;
        for k in 0..is_visited.len() {
            if is_visited[k] {
                continue;
            }
            let v = wipe_volumes[prev as usize][curr_layer_extruders[k] as usize];
            // Upstream compares a `float` against an `int`; the int is promoted
            // to float for the comparison, then truncated on assignment.
            if v < target_cost as f32 || (v == target_cost as f32 && prev == curr_layer_extruders[k]) {
                target_idx = k as i64;
                target_cost = v as i32;
            }
        }
        debug_assert!(target_idx != -1);
        let target_idx = target_idx as usize;
        cost += target_cost as f32;
        best_seq.push(curr_layer_extruders[target_idx]);
        prev_filament = Some(curr_layer_extruders[target_idx]);
        is_visited[target_idx] = true;
        idx -= 1;
    }
    if let Some(c) = min_cost {
        *c = cost;
    }
    best_seq
}

/// `std::next_permutation(first, last)`: rearrange into the next
/// lexicographically greater permutation, returning `false` (and resetting to
/// the sorted order) when there is none.
fn next_permutation<T: Ord>(v: &mut [T]) -> bool {
    if v.len() < 2 {
        return false;
    }
    let mut i = v.len() - 1;
    loop {
        let ii = i;
        i -= 1;
        if v[i] < v[ii] {
            let mut j = v.len() - 1;
            while !(v[i] < v[j]) {
                j -= 1;
            }
            v.swap(i, j);
            v[ii..].reverse();
            return true;
        }
        if i == 0 {
            v.reverse();
            return false;
        }
    }
}

/// `solve_extruder_order_with_forcast(...)`: brute force both this layer's and
/// the next layer's permutations, scoring the pair, and keep this layer's half
/// of the cheapest pair.
///
/// Quirk preserved: `get_filament_change_count` is evaluated *inside* the inner
/// permutation loop but reads `next_layer_extruders` -- which the inner loop is
/// permuting -- so `total_change` genuinely varies per inner iteration even
/// though the call looks loop invariant. `curr_layer_cost > best_cost`
/// short-circuits the inner loop entirely, which is why the two layers are
/// sorted first (so the permutation walk starts from the lexicographic minimum).
pub fn solve_extruder_order_with_forcast(
    wipe_volumes: &[Vec<f32>],
    curr_layer_extruders: &[u32],
    next_layer_extruders: &[u32],
    start_extruder_id: Option<u32>,
    min_cost: Option<&mut f32>,
) -> Vec<u32> {
    let mut curr: Vec<u32> = curr_layer_extruders.to_vec();
    let mut next: Vec<u32> = next_layer_extruders.to_vec();
    curr.sort_unstable();
    next.sort_unstable();
    let mut best_cost = f32::MAX;
    let mut best_change = i32::MAX;
    let mut best_seq: Vec<u32> = Vec::new();

    let get_filament_change_count = |curr_seq: &[u32], next_seq: &[u32], start: Option<u32>| {
        let mut count = 0i32;
        let mut prev = start;
        for seq in [curr_seq, next_seq] {
            for &eid in seq {
                if let Some(p) = prev {
                    if p != eid {
                        count += 1;
                    }
                }
                prev = Some(eid);
            }
        }
        count
    };

    loop {
        let mut prev_extruder_1 = start_extruder_id;
        let mut curr_layer_cost = 0.0f32;
        for &e in &curr {
            if let Some(p) = prev_extruder_1 {
                curr_layer_cost += wipe_volumes[p as usize][e as usize];
            }
            prev_extruder_1 = Some(e);
        }
        if curr_layer_cost > best_cost {
            if !next_permutation(&mut curr) {
                break;
            }
            continue;
        }
        loop {
            let mut prev_extruder_2 = prev_extruder_1;
            let mut total_cost = curr_layer_cost;
            let total_change = get_filament_change_count(&curr, &next, start_extruder_id);
            for &e in &next {
                if let Some(p) = prev_extruder_2 {
                    total_cost += wipe_volumes[p as usize][e as usize];
                }
                prev_extruder_2 = Some(e);
            }
            if total_cost < best_cost || (total_cost == best_cost && total_change < best_change) {
                best_cost = total_cost;
                best_seq = curr.clone();
                best_change = total_change;
            }
            if !next_permutation(&mut next) {
                break;
            }
        }
        if !next_permutation(&mut curr) {
            break;
        }
    }

    if let Some(c) = min_cost {
        let mut real_cost = 0.0f32;
        let mut prev = start_extruder_id;
        for &e in &best_seq {
            if let Some(p) = prev {
                real_cost += wipe_volumes[p as usize][e as usize];
            }
            prev = Some(e);
        }
        *c = real_cost;
    }
    best_seq
}

/// `solve_extruder_order(wipe_volumes, all_extruders, start_extruder_id,
/// min_cost)`: the shortest Hamiltonian path, by Held-Karp bitmask DP.
///
/// Quirks preserved:
///
/// * the DP table is initialised to `0x7fffffff` as a *float*, i.e.
///   `2147483648.0` after rounding, not `f32::MAX`;
/// * the `state & 1` guard restricts the DP to states that contain the start
///   node, which is index 0 after the swap above;
/// * the final destination scan skips `all_extruders[dst] == start_extruder_id`
///   and writes `*min_cost` inside the loop, so the reported cost is the cost
///   of the last improving destination -- which is the chosen one.
pub fn solve_extruder_order(
    wipe_volumes: &[Vec<f32>],
    all_extruders: &[u32],
    start_extruder_id: Option<u32>,
    min_cost: Option<&mut f32>,
) -> Vec<u32> {
    let mut all: Vec<u32> = all_extruders.to_vec();
    let mut add_start_extruder_flag = false;
    let start_extruder_id = if let Some(s) = start_extruder_id {
        match all.iter().position(|&e| e == s) {
            None => {
                all.insert(0, s);
                add_start_extruder_flag = true;
            }
            Some(i) => all.swap(0, i),
        }
        s
    } else {
        all[0]
    };

    let n = all.len();
    let iterations = 1usize << n;
    let final_state = iterations - 1;
    // 0x7fffffff as a float.
    let inf = 0x7fffffffu32 as f32;
    let mut cache = vec![vec![inf; n]; iterations];
    let mut prev = vec![vec![-1i32; n]; iterations];
    cache[1][0] = 0.;
    for state in 0..iterations {
        if state & 1 == 0 {
            continue;
        }
        for target in 0..n {
            if state >> target & 1 == 0 {
                continue;
            }
            for mid_point in 0..n {
                if state >> mid_point & 1 == 0 {
                    continue;
                }
                let tmp = cache[state - (1 << target)][mid_point]
                    + wipe_volumes[all[mid_point] as usize][all[target] as usize];
                if cache[state][target] > tmp {
                    cache[state][target] = tmp;
                    prev[state][target] = mid_point as i32;
                }
            }
        }
    }

    let mut cost = f32::MAX;
    let mut final_dst = 0usize;
    let mut reported: Option<f32> = None;
    for dst in 0..n {
        if all[dst] != start_extruder_id && cost > cache[final_state][dst] {
            cost = cache[final_state][dst];
            reported = Some(cost);
            final_dst = dst;
        }
    }
    if let (Some(c), Some(r)) = (min_cost, reported) {
        *c = r;
    }

    let mut path: Vec<u32> = Vec::new();
    let mut curr_state = final_state;
    let mut curr_point: i32 = final_dst as i32;
    while curr_point != -1 {
        path.push(all[curr_point as usize]);
        let mid_point = prev[curr_state][curr_point as usize];
        curr_state -= 1 << curr_point;
        curr_point = mid_point;
    }

    if add_start_extruder_flag {
        path.pop();
    }
    path.reverse();
    path
}

/// `collect_filaments_in_groups<T>(group, filament_list)`: the members of
/// `filament_list` that belong to `group`, in `filament_list` order.
fn collect_filaments_in_groups(group: &std::collections::HashSet<u32>, list: &[u32]) -> Vec<u32> {
    list.iter().copied().filter(|f| group.contains(f)).collect()
}

/// `get_extruders_order(...)`: the best filament order for one nozzle.
pub fn get_extruders_order(
    wipe_volumes: &[Vec<f32>],
    curr_layer_extruders: &[u32],
    next_layer_extruders: &[u32],
    start_extruder_id: Option<u32>,
    use_forcast: bool,
    cost: Option<&mut f32>,
) -> Vec<u32> {
    if curr_layer_extruders.is_empty() {
        if let Some(c) = cost {
            *c = 0.;
        }
        return curr_layer_extruders.to_vec();
    }
    if curr_layer_extruders.len() == 1 {
        if let Some(c) = cost {
            *c = 0.;
            if let Some(s) = start_extruder_id {
                *c = wipe_volumes[s as usize][curr_layer_extruders[0] as usize];
            }
        }
        return curr_layer_extruders.to_vec();
    }

    if use_forcast {
        solve_extruder_order_with_forcast(
            wipe_volumes,
            curr_layer_extruders,
            next_layer_extruders,
            start_extruder_id,
            cost,
        )
    } else if curr_layer_extruders.len() <= 20 {
        solve_extruder_order(wipe_volumes, curr_layer_extruders, start_extruder_id, cost)
    } else {
        solve_extruder_order_with_greedy(wipe_volumes, curr_layer_extruders, start_extruder_id, cost)
    }
}

/// `reorder_filaments_for_minimum_flush_volume(...)`.
///
/// `get_custom_seq(layer_idx, &mut out_seq) -> bool` mirrors upstream's
/// `std::optional<std::function<bool(int, std::vector<int>&)>>`: it fills
/// `out_seq` with a 1-based custom sequence for that layer and returns whether
/// it did.
///
/// Returns the total flush volume, and writes the per-layer filament sequences
/// into `filament_sequences` when it is `Some`.
///
/// Quirk preserved: `cost` is an `int` accumulating `float` additions, so every
/// per-layer cost is truncated as it is added.
///
/// The `caches` map is keyed by upstream's 128-bit bitmask of
/// (prev extruder, next layer set, current layer set). It is a pure memo: the
/// iteration over it never affects output order, so a `HashMap` is fine.
#[allow(clippy::type_complexity)]
pub fn reorder_filaments_for_minimum_flush_volume(
    filament_lists: &[u32],
    filament_maps: &[i32],
    layer_filaments: &[Vec<u32>],
    flush_matrix: &[FlushMatrix],
    get_custom_seq: Option<&dyn Fn(usize, &mut Vec<i32>) -> bool>,
    filament_sequences: Option<&mut Vec<Vec<u32>>>,
) -> i32 {
    // Only when the layer filament count is <= 5 do we forecast.
    const MAX_N_WITH_FORCAST: usize = 5;
    let mut cost: i32 = 0;
    let mut groups: Vec<std::collections::HashSet<u32>> = vec![Default::default(); 2];
    let mut layer_sequences: Vec<Vec<Vec<u32>>> = vec![Vec::new(), Vec::new()];
    // A `BTreeMap` because upstream's `std::map` is ordered and the "first
    // custom layer" lookup below depends on that order.
    let mut custom_layer_sequence_map: std::collections::BTreeMap<usize, Vec<u32>> = Default::default();

    // Group the filaments.
    for (i, &m) in filament_maps.iter().enumerate() {
        if i >= filament_lists.len() {
            break;
        }
        if m == 0 {
            groups[0].insert(filament_lists[i]);
        }
        if m == 1 {
            groups[1].insert(filament_lists[i]);
        }
    }

    // Store the custom layer sequences.
    for (layer, curr_lf) in layer_filaments.iter().enumerate() {
        let mut custom_filament_seq: Vec<i32> = Vec::new();
        let has = get_custom_seq
            .map(|f| f(layer, &mut custom_filament_seq))
            .unwrap_or(false);
        if has && !custom_filament_seq.is_empty() {
            let mut unsigned_seq: Vec<u32> = Vec::new();
            for extruder in custom_filament_seq {
                let unsign_extruder = (extruder as u32).wrapping_sub(1);
                if curr_lf.contains(&unsign_extruder) {
                    unsigned_seq.push(unsign_extruder);
                }
            }
            debug_assert_eq!(curr_lf.len(), unsigned_seq.len());
            custom_layer_sequence_map.insert(layer, unsigned_seq);
        }
    }

    // The 128-bit hash key: bits 31-0 the current layer's filaments, 63-32 the
    // next layer's, 95-64 the previous extruder.
    let extruders_to_hash_key = |curr: &[u32], next: &[u32], prev: Option<u32>, forcast: bool| {
        let mut key: u128 = 0;
        if let Some(p) = prev {
            key |= 1u128 << (64 + p);
        }
        if forcast {
            for &item in next {
                key |= 1u128 << (32 + item);
            }
        }
        for &item in curr {
            key |= 1u128 << item;
        }
        key
    };

    // Get the best layer sequence, per group.
    for idx in 0..groups.len() {
        if groups[idx].is_empty() {
            continue;
        }
        let mut current_extruder_id: Option<u32> = None;
        let mut caches: HashMap<u128, (f32, Vec<u32>)> = HashMap::new();

        for (layer, curr_lf) in layer_filaments.iter().enumerate() {
            if let Some(custom) = custom_layer_sequence_map.get(&layer) {
                let sequence_in_group = collect_filaments_in_groups(&groups[idx], custom);
                let mut tmp_cost = 0.0f32;
                let mut prev = current_extruder_id;
                for &f in &sequence_in_group {
                    if let Some(p) = prev {
                        tmp_cost += flush_matrix[idx][p as usize][f as usize];
                    }
                    prev = Some(f);
                }
                cost += tmp_cost as i32;
                if let Some(&last) = sequence_in_group.last() {
                    current_extruder_id = Some(last);
                }
                // Insert an empty array.
                if filament_sequences.is_some() {
                    layer_sequences[idx].push(Vec::new());
                }
                continue;
            }

            let filament_used_in_group = collect_filaments_in_groups(&groups[idx], curr_lf);
            let next_lf: &[u32] = if layer + 1 < layer_filaments.len() {
                &layer_filaments[layer + 1]
            } else {
                &[]
            };
            let filament_used_in_group_next_layer = collect_filaments_in_groups(&groups[idx], next_lf);

            let use_forcast = filament_used_in_group.len() <= MAX_N_WITH_FORCAST
                && filament_used_in_group_next_layer.len() <= MAX_N_WITH_FORCAST;
            let mut tmp_cost = 0.0f32;
            let hash_key = extruders_to_hash_key(
                &filament_used_in_group,
                &filament_used_in_group_next_layer,
                current_extruder_id,
                use_forcast,
            );
            let sequence = if let Some((c, s)) = caches.get(&hash_key) {
                tmp_cost = *c;
                s.clone()
            } else {
                let s = get_extruders_order(
                    &flush_matrix[idx],
                    &filament_used_in_group,
                    &filament_used_in_group_next_layer,
                    current_extruder_id,
                    use_forcast,
                    Some(&mut tmp_cost),
                );
                caches.insert(hash_key, (tmp_cost, s.clone()));
                s
            };

            debug_assert_eq!(sequence.len(), filament_used_in_group.len());

            if filament_sequences.is_some() {
                layer_sequences[idx].push(sequence.clone());
            }
            if let Some(&last) = sequence.last() {
                current_extruder_id = Some(last);
            }
            cost += tmp_cost as i32;
        }
    }

    // Merge the two groups' per-layer sequences.
    if let Some(out) = filament_sequences {
        out.clear();
        out.resize(layer_filaments.len(), Vec::new());
        let mut last_group_id = 0i32;
        // If last_group == 0, print group 0 first, else group 1 first.
        if let Some((&first_layer, first_layer_filaments)) = custom_layer_sequence_map.iter().next() {
            debug_assert!(!first_layer_filaments.is_empty());
            let first_group = i32::from(!groups[0].contains(&first_layer_filaments[0]));
            last_group_id = if first_layer & 1 == 1 {
                i32::from(first_group == 0)
            } else {
                first_group
            };
        }

        // `layer` indexes `out` and both `layer_sequences` groups, so the
        // index form is the faithful one.
        #[allow(clippy::needless_range_loop)]
        for layer in 0..layer_filaments.len() {
            if let Some(custom) = custom_layer_sequence_map.get(&layer) {
                out[layer] = custom.clone();
                if let Some(&last) = out[layer].last() {
                    last_group_id = i32::from(!groups[0].contains(&last));
                }
                continue;
            }
            if last_group_id == 1 {
                // Try to reuse the last group.
                if let Some(s) = layer_sequences[1].get(layer) {
                    out[layer].extend_from_slice(s);
                }
                if let Some(s) = layer_sequences[0].get(layer) {
                    if !s.is_empty() {
                        out[layer].extend_from_slice(s);
                        last_group_id = 0;
                    }
                }
            } else if last_group_id == 0 {
                if let Some(s) = layer_sequences[0].get(layer) {
                    out[layer].extend_from_slice(s);
                }
                if let Some(s) = layer_sequences[1].get(layer) {
                    if !s.is_empty() {
                        out[layer].extend_from_slice(s);
                        last_group_id = 1;
                    }
                }
            }
        }
    }

    cost
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A symmetric flush matrix where switching costs `10 * |a - b|` and
    /// staying on the same filament is free.
    fn wipe(n: usize) -> Vec<Vec<f32>> {
        (0..n)
            .map(|i| (0..n).map(|j| 10.0 * (i as f32 - j as f32).abs()).collect())
            .collect()
    }

    #[test]
    fn next_permutation_matches_std() {
        let mut v = vec![1, 2, 3];
        let mut seen = vec![v.clone()];
        while next_permutation(&mut v) {
            seen.push(v.clone());
        }
        assert_eq!(
            seen,
            vec![
                vec![1, 2, 3],
                vec![1, 3, 2],
                vec![2, 1, 3],
                vec![2, 3, 1],
                vec![3, 1, 2],
                vec![3, 2, 1],
            ]
        );
        // The last call wraps back to sorted order and returns false.
        assert_eq!(v, vec![1, 2, 3]);
        // Degenerate inputs.
        let mut one = vec![7];
        assert!(!next_permutation(&mut one));
        let mut none: Vec<u32> = vec![];
        assert!(!next_permutation(&mut none));
    }

    /// A single filament is the trivial ordering, at zero cost when it is
    /// already loaded.
    #[test]
    fn one_filament_is_trivial() {
        let w = wipe(4);
        let mut cost = -1.0f32;
        let out = get_extruders_order(&w, &[2], &[], Some(2), false, Some(&mut cost));
        assert_eq!(out, vec![2]);
        assert_eq!(cost, 0.0);
        // Coming from a different filament costs the switch.
        let mut cost = -1.0f32;
        let out = get_extruders_order(&w, &[2], &[], Some(0), false, Some(&mut cost));
        assert_eq!(out, vec![2]);
        assert_eq!(cost, 20.0);
    }

    /// The exact solver walks the filaments in the order that minimises the
    /// total switch cost. With a `|a-b|` metric and a start at 0 that is
    /// simply ascending.
    #[test]
    fn the_exact_solver_finds_the_cheapest_path() {
        let w = wipe(5);
        let mut cost = -1.0f32;
        let out = solve_extruder_order(&w, &[3, 1, 2], Some(0), Some(&mut cost));
        assert_eq!(out, vec![1, 2, 3], "ascending is cheapest from 0");
        // 0->1->2->3 = 10 + 10 + 10; the start hop is part of the path cost.
        assert_eq!(cost, 30.0);
    }

    /// Every required filament is visited exactly once, whichever solver runs.
    #[test]
    fn every_solver_visits_each_filament_once() {
        let w = wipe(6);
        let want: std::collections::BTreeSet<u32> = [4, 0, 2, 5].into_iter().collect();
        for out in [
            solve_extruder_order(&w, &[4, 0, 2, 5], Some(1), None),
            solve_extruder_order_with_greedy(&w, &[4, 0, 2, 5], Some(1), None),
            solve_extruder_order_with_forcast(&w, &[4, 0, 2, 5], &[1, 3], Some(1), None),
        ] {
            assert_eq!(out.len(), 4, "no duplicates or drops: {out:?}");
            assert_eq!(
                out.iter().copied().collect::<std::collections::BTreeSet<_>>(),
                want,
                "{out:?}"
            );
        }
    }

    /// The greedy solver is a lower bound on quality but never worse than
    /// visiting in the given order; on this metric it happens to be optimal.
    #[test]
    fn the_greedy_solver_agrees_with_the_exact_one_on_a_metric_matrix() {
        let w = wipe(5);
        let mut exact_cost = 0.0f32;
        let exact = solve_extruder_order(&w, &[3, 1, 4], Some(0), Some(&mut exact_cost));
        let mut greedy_cost = 0.0f32;
        let greedy = solve_extruder_order_with_greedy(&w, &[3, 1, 4], Some(0), Some(&mut greedy_cost));
        assert_eq!(exact, greedy);
        assert_eq!(exact_cost, greedy_cost);
    }

    /// A single-extruder print: every layer needs filament 0 only, so the
    /// reordering is the identity and the flush cost is zero.
    #[test]
    fn a_single_filament_print_reorders_to_itself_at_zero_cost() {
        let layers: Vec<Vec<u32>> = vec![vec![0]; 8];
        let flush = vec![wipe(1)];
        let mut out: Vec<Vec<u32>> = Vec::new();
        let cost =
            reorder_filaments_for_minimum_flush_volume(&[0], &[0], &layers, &flush, None, Some(&mut out));
        assert_eq!(cost, 0);
        assert_eq!(out, layers);
    }

    /// A two-filament print: every layer still visits both filaments, and the
    /// order is chosen to avoid a switch at each layer boundary -- so the
    /// sequence alternates.
    #[test]
    fn a_two_filament_print_alternates_to_avoid_boundary_switches() {
        let layers: Vec<Vec<u32>> = vec![vec![0, 1]; 4];
        let flush = vec![wipe(2)];
        let mut out: Vec<Vec<u32>> = Vec::new();
        let cost = reorder_filaments_for_minimum_flush_volume(
            &[0, 1],
            &[0, 0],
            &layers,
            &flush,
            None,
            Some(&mut out),
        );
        assert_eq!(out.len(), 4);
        for (i, seq) in out.iter().enumerate() {
            assert_eq!(
                seq.iter().copied().collect::<std::collections::BTreeSet<_>>(),
                [0u32, 1].into_iter().collect::<std::collections::BTreeSet<_>>(),
                "layer {i} still visits both filaments: {seq:?}"
            );
        }
        // Consecutive layers hand over without a switch: the last filament of
        // one layer is the first of the next.
        for pair in out.windows(2) {
            assert_eq!(
                *pair[0].last().unwrap(),
                pair[1][0],
                "no switch at the layer boundary: {pair:?}"
            );
        }
        assert!(cost > 0, "some flushing is unavoidable within a layer");
    }

    /// A custom sequence for a layer is used verbatim.
    #[test]
    fn a_custom_layer_sequence_is_honoured() {
        let layers: Vec<Vec<u32>> = vec![vec![0, 1, 2]; 3];
        let flush = vec![wipe(3)];
        let mut out: Vec<Vec<u32>> = Vec::new();
        // 1-based, for layer 1 only.
        let custom = |layer: usize, seq: &mut Vec<i32>| {
            if layer == 1 {
                *seq = vec![3, 1, 2];
                true
            } else {
                false
            }
        };
        reorder_filaments_for_minimum_flush_volume(
            &[0, 1, 2],
            &[0, 0, 0],
            &layers,
            &flush,
            Some(&custom),
            Some(&mut out),
        );
        assert_eq!(out[1], vec![2, 0, 1], "the 1-based custom order, zero based");
    }
}

//! `std::sort(first, last, pred)` exactly as the Microsoft C++ Standard Library
//! implements it (`<algorithm>`, MSVC STL 14.29.30133): introsort, i.e. a
//! median-of-three / Tukey-ninther quicksort that falls back to insertion sort
//! at 32 elements and to heapsort after `1.5 log2(N)` divisions.
//!
//! Copyright (c) Microsoft Corporation.
//! SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//! (ported into this AGPL-3.0-or-later crate; the licence is compatible).
//!
//! # Why this exists
//!
//! `std::sort` is not stable, and the order it leaves equal elements in is part
//! of the output of the OrcaSlicer 2.3.2 Windows build this port is measured
//! against. Where a comparator can tie and the tie order reaches the G-code,
//! a Rust stable sort picks a different, equally valid, order. Using this
//! function at such a site makes the port faithful to the *Windows build* of
//! OrcaSlicer, not only to its source; that is a deliberate, per-site
//! decision, recorded where it is used.
//!
//! # How it is ported
//!
//! The algorithm is expressed on an index array: every `*_Hole = move(*_Idx)`,
//! `_Val = move(*_Mid)` and `iter_swap` of the original is replayed as the same
//! operation on `usize` indices into the caller's slice, and the predicate
//! always compares the elements those indices name. The final permutation is
//! then applied to the slice. Because the moves are replayed one for one, the
//! sequence of predicate calls and the final arrangement are exactly those of
//! the C++ code, ties included. `_DEBUG_LT_PRED` is the plain predicate call in
//! a release build.
//!
//! `_Push_heap_by_index` was missing from the extract this was first ported from
//! and was written from recall; it has since been checked line by line against
//! the same MSVC 14.29.30133 `<algorithm>` (the `_Top < _Hole` short-circuit
//! before the predicate, `(_Hole - 1) >> 1` for the parent, the final drop) and
//! matches. Only the heapsort fallback reaches it.
//!
//! # It is measured, not insurance
//!
//! Replacing `msvc_sort_by` with Rust's stable `sort_by` at the *one* site in
//! `fill/fill_base.rs`'s `connect_infill` that sorts boundary arches by arc
//! length changes **14 of the 56 accuracy corpus cases**, byte for byte, and in
//! 26 of the 28 metric comparisons across those cases the MSVC order is the one
//! closer to the OrcaSlicer ground truth. Two examples, MSVC against stable:
//!
//! | case | filament | print time |
//! |---|---|---|
//! | `M1-P18` | +0.00011% vs -0.18531% | -0.018% vs -0.491% |
//! | `M1-P21` | -0.00003% vs +0.20134% | +0.007% vs +1.697% |
//!
//! (`M5-P21` is the one case stable wins, at +0.0019% against +0.0359%.)
//! Measured with two release binaries built from one commit in an isolated
//! worktree, differing only in that call, each run over the whole corpus.
//!
//! This is worth stating because a single-case experiment can and did suggest
//! the opposite: swapping that site and slicing `M1-F1` alone leaves the file
//! byte-identical, because whether a tie is *reached* depends on the infill
//! geometry. One case proves nothing here; the corpus does.

/// `_ISORT_MAX`: the maximum size for insertion sort.
const ISORT_MAX: usize = 32;

/// `std::sort(v.begin(), v.end(), less)` with MSVC STL 14.29's tie order.
/// `less` must be a strict weak ordering, as for `std::sort`.
pub fn msvc_sort_by<T, F>(v: &mut [T], mut less: F)
where
    F: FnMut(&T, &T) -> bool,
{
    let n = v.len();
    if n < 2 {
        return;
    }
    let mut idx: Vec<usize> = (0..n).collect();
    {
        let mut pred = |a: usize, b: usize| less(&v[a], &v[b]);
        sort_unchecked(&mut idx, 0, n, n as isize, &mut pred);
    }
    apply_permutation(v, idx);
}

/// Rearrange `v` so that `v_new[i] = v_old[perm[i]]`, by cycle-following swaps.
fn apply_permutation<T>(v: &mut [T], mut perm: Vec<usize>) {
    for i in 0..perm.len() {
        let mut current = i;
        while perm[current] != i {
            let next = perm[current];
            v.swap(current, next);
            perm[current] = current;
            current = next;
        }
        perm[current] = current;
    }
}

/// `_Insertion_sort_unchecked(_First, _Last, _Pred)`.
fn insertion_sort_unchecked(
    a: &mut [usize],
    first: usize,
    last: usize,
    pred: &mut impl FnMut(usize, usize) -> bool,
) {
    if first == last {
        return;
    }
    let mut mid = first;
    loop {
        mid += 1;
        if mid == last {
            break;
        }
        // order next element
        let mut hole = mid;
        let val = a[mid];

        if pred(val, a[first]) {
            // found new earliest element, move to front
            // `_Move_backward_unchecked(_First, _Mid, ++_Hole)`
            hole += 1;
            let mut src = mid;
            let mut dst = hole;
            while src != first {
                src -= 1;
                dst -= 1;
                a[dst] = a[src];
            }
            a[first] = val;
        } else {
            // look for insertion point after first
            let mut prev = hole;
            loop {
                prev -= 1;
                if !pred(val, a[prev]) {
                    break;
                }
                a[hole] = a[prev]; // move hole down
                hole = prev;
            }
            a[hole] = val; // insert element in hole
        }
    }
}

/// `_Med3_unchecked(_First, _Mid, _Last, _Pred)`: sort median of three elements to middle.
fn med3_unchecked(
    a: &mut [usize],
    first: usize,
    mid: usize,
    last: usize,
    pred: &mut impl FnMut(usize, usize) -> bool,
) {
    if pred(a[mid], a[first]) {
        a.swap(mid, first);
    }

    if pred(a[last], a[mid]) {
        // swap middle and last, then test first again
        a.swap(last, mid);

        if pred(a[mid], a[first]) {
            a.swap(mid, first);
        }
    }
}

/// `_Guess_median_unchecked(_First, _Mid, _Last, _Pred)`: sort median element to middle.
/// `last` is inclusive here, as in the caller.
fn guess_median_unchecked(
    a: &mut [usize],
    first: usize,
    mid: usize,
    last: usize,
    pred: &mut impl FnMut(usize, usize) -> bool,
) {
    let count = last - first;
    if 40 < count {
        // Tukey's ninther
        let step = (count + 1) >> 3;
        let two_step = step << 1; // note: intentionally discards low-order bit
        med3_unchecked(a, first, first + step, first + two_step, pred);
        med3_unchecked(a, mid - step, mid, mid + step, pred);
        med3_unchecked(a, last - two_step, last - step, last, pred);
        med3_unchecked(a, first + step, mid, last - step, pred);
    } else {
        med3_unchecked(a, first, mid, last, pred);
    }
}

/// `_Partition_by_median_guess_unchecked(_First, _Last, _Pred)`.
fn partition_by_median_guess_unchecked(
    a: &mut [usize],
    first: usize,
    last: usize,
    pred: &mut impl FnMut(usize, usize) -> bool,
) -> (usize, usize) {
    let mid = first + ((last - first) >> 1);
    guess_median_unchecked(a, first, mid, last - 1, pred);
    let mut pfirst = mid;
    let mut plast = pfirst + 1;

    while first < pfirst && !pred(a[pfirst - 1], a[pfirst]) && !pred(a[pfirst], a[pfirst - 1]) {
        pfirst -= 1;
    }

    while plast < last && !pred(a[plast], a[pfirst]) && !pred(a[pfirst], a[plast]) {
        plast += 1;
    }

    let mut gfirst = plast;
    let mut glast = pfirst;

    loop {
        // partition
        while gfirst < last {
            if pred(a[pfirst], a[gfirst]) {
                // continue
            } else if pred(a[gfirst], a[pfirst]) {
                break;
            } else if plast != gfirst {
                a.swap(plast, gfirst);
                plast += 1;
            } else {
                plast += 1;
            }
            gfirst += 1;
        }

        while first < glast {
            if pred(a[glast - 1], a[pfirst]) {
                // continue
            } else if pred(a[pfirst], a[glast - 1]) {
                break;
            } else {
                pfirst -= 1;
                if pfirst != glast - 1 {
                    a.swap(pfirst, glast - 1);
                }
            }
            glast -= 1;
        }

        if glast == first && gfirst == last {
            return (pfirst, plast);
        }

        if glast == first {
            // no room at bottom, rotate pivot upward
            if plast != gfirst {
                a.swap(pfirst, plast);
            }

            plast += 1;
            a.swap(pfirst, gfirst);
            pfirst += 1;
            gfirst += 1;
        } else if gfirst == last {
            // no room at top, rotate pivot downward
            glast -= 1;
            pfirst -= 1;
            if glast != pfirst {
                a.swap(glast, pfirst);
            }

            plast -= 1;
            a.swap(pfirst, plast);
        } else {
            glast -= 1;
            a.swap(gfirst, glast);
            gfirst += 1;
        }
    }
}

/// `_Push_heap_by_index(_First, _Hole, _Bottom, _Val, _Pred)`: percolate `hole`
/// up towards `bottom` (the top of the subheap), then drop `val` into it.
///
/// Checked against MSVC 14.29.30133 `<algorithm>`; see the module doc.
fn push_heap_by_index(
    a: &mut [usize],
    mut hole: usize,
    bottom: usize,
    val: usize,
    pred: &mut impl FnMut(usize, usize) -> bool,
) {
    while bottom < hole {
        let idx = (hole - 1) >> 1;
        if !pred(a[idx], val) {
            break;
        }
        // move _Hole up to parent
        a[hole] = a[idx];
        hole = idx;
    }
    a[hole] = val; // drop _Val into final hole
}

/// `_Pop_heap_hole_by_index(_First, _Hole, _Bottom, _Val, _Pred)`: percolate
/// `hole` to `bottom`, then push `val`. Indices are relative to `first`.
fn pop_heap_hole_by_index(
    a: &mut [usize],
    first: usize,
    hole: usize,
    bottom: usize,
    val: usize,
    pred: &mut impl FnMut(usize, usize) -> bool,
) {
    debug_assert!(bottom > 0);
    let top = hole;
    let mut hole = hole;
    let mut idx = hole;

    // Check whether _Idx can have a child before calculating that child's index,
    // since calculating the child's index can trigger integer overflows.
    let max_sequence_non_leaf = (bottom - 1) >> 1;
    while idx < max_sequence_non_leaf {
        // move _Hole down to larger child
        idx = 2 * idx + 2;
        if pred(a[first + idx], a[first + (idx - 1)]) {
            idx -= 1;
        }
        a[first + hole] = a[first + idx];
        hole = idx;
    }

    if idx == max_sequence_non_leaf && bottom % 2 == 0 {
        // only child at bottom, move _Hole down to it
        a[first + hole] = a[first + (bottom - 1)];
        hole = bottom - 1;
    }

    push_heap_by_index(&mut a[first..], hole, top, val, pred);
}

/// `_Make_heap_unchecked(_First, _Last, _Pred)`: make `[first, last)` into a heap.
fn make_heap_unchecked(
    a: &mut [usize],
    first: usize,
    last: usize,
    pred: &mut impl FnMut(usize, usize) -> bool,
) {
    let bottom = last - first;
    let mut hole = bottom >> 1;
    while hole > 0 {
        // reheap top half, bottom to top
        hole -= 1;
        let val = a[first + hole];
        pop_heap_hole_by_index(a, first, hole, bottom, val, pred);
    }
}

/// `_Sort_heap_unchecked(_First, _Last, _Pred)`: order a heap by repeatedly
/// popping (`_Pop_heap_unchecked` / `_Pop_heap_hole_unchecked` inlined).
fn sort_heap_unchecked(
    a: &mut [usize],
    first: usize,
    mut last: usize,
    pred: &mut impl FnMut(usize, usize) -> bool,
) {
    while last - first >= 2 {
        // _Pop_heap_unchecked(_First, _Last, _Pred)
        let l = last - 1;
        let val = a[l];
        // _Pop_heap_hole_unchecked(_First, l, l, val): *_Dest = move(*_First)
        a[l] = a[first];
        pop_heap_hole_by_index(a, first, 0, l - first, val, pred);
        last -= 1;
    }
}

/// `_Sort_unchecked(_First, _Last, _Ideal, _Pred)`.
fn sort_unchecked(
    a: &mut [usize],
    mut first: usize,
    mut last: usize,
    mut ideal: isize,
    pred: &mut impl FnMut(usize, usize) -> bool,
) {
    loop {
        if last - first <= ISORT_MAX {
            // small
            insertion_sort_unchecked(a, first, last, pred);
            return;
        }

        if ideal <= 0 {
            // heap sort if too many divisions
            make_heap_unchecked(a, first, last, pred);
            sort_heap_unchecked(a, first, last, pred);
            return;
        }

        // divide and conquer by quicksort
        let mid = partition_by_median_guess_unchecked(a, first, last, pred);

        ideal = (ideal >> 1) + (ideal >> 2); // allow 1.5 log2(N) divisions

        if mid.0 - first < last - mid.1 {
            // loop on second half
            sort_unchecked(a, first, mid.0, ideal, pred);
            first = mid.1;
        } else {
            // loop on first half
            sort_unchecked(a, mid.1, last, ideal, pred);
            last = mid.0;
        }
    }
}

/// The heapsort fallback on its own (`_Make_heap_unchecked` then
/// `_Sort_heap_unchecked`), for tests.
#[cfg(test)]
fn msvc_heap_sort_by<T, F>(v: &mut [T], mut less: F)
where
    F: FnMut(&T, &T) -> bool,
{
    let n = v.len();
    let mut idx: Vec<usize> = (0..n).collect();
    {
        let mut pred = |a: usize, b: usize| less(&v[a], &v[b]);
        if n >= 1 {
            make_heap_unchecked(&mut idx, 0, n, &mut pred);
            sort_heap_unchecked(&mut idx, 0, n, &mut pred);
        }
    }
    apply_permutation(v, idx);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `(key, tag)` pairs sorted by key only; the tags expose the tie order.
    fn tags(v: &[(i32, char)]) -> String {
        v.iter().map(|p| p.1).collect()
    }

    /// Insertion sort (n <= 32) is stable: hand-traced, equal keys never pass
    /// each other because `_Pred(_Val, *_Prev)` is false on a tie.
    #[test]
    fn insertion_sort_keeps_ties_in_input_order() {
        let mut v = vec![(2, 'a'), (1, 'b'), (2, 'c'), (1, 'd'), (0, 'e')];
        msvc_sort_by(&mut v, |l, r| l.0 < r.0);
        assert_eq!(tags(&v), "ebdac");
    }

    /// Hand trace of the heapsort fallback on four elements with keys
    /// [1, 1, 0, 1] tagged a b c d.
    ///
    /// make_heap: bottom = 4, hole = 1: val = b, max_non_leaf = 1, idx == 1 and
    /// bottom even, so the hole moves to 3 (d goes to 1), push b at 3 with
    /// top 1: parent 1 is d, pred(d, b) false: [a d c b]. hole = 0: val = a,
    /// idx 0 < 1: idx = 2; pred(c, d) is 0 < 1, true, idx = 1: hole 0 <- d,
    /// hole = 1; idx == 1, bottom even: hole 1 <- b, hole = 3; push a at 3 top
    /// 0: parent 1 is b, pred(b, a) false: [d b c a].
    /// pop (last = 4): val = a, [.. 3] <- d; bottom 3, max_non_leaf 1, idx 0:
    /// idx = 2, pred(c, b) true, idx = 1, hole 0 <- b, hole 1; idx == 1 but
    /// bottom odd; push a at 1 top 0: pred(b, a) false: [b a c d].
    /// pop (last = 3): val = c, [2] <- b; bottom 2, max_non_leaf 0, idx 0 == 0
    /// and bottom even: hole 0 <- a[1] = a, hole 1; push c at 1 top 0:
    /// parent 0 is a, pred(a, c) false: [a c b d].
    /// pop (last = 2): val = c, [1] <- a; bottom 1, max_non_leaf 0, bottom odd;
    /// push c at 0: [c a b d].
    #[test]
    fn heap_sort_matches_a_hand_trace() {
        let mut v = vec![(1, 'a'), (1, 'b'), (0, 'c'), (1, 'd')];
        msvc_heap_sort_by(&mut v, |l, r| l.0 < r.0);
        assert_eq!(tags(&v), "cabd");
    }

    /// Above 32 elements the quicksort partition runs and ties are no longer
    /// kept in input order. 33 elements `e0..e32`, key 0 for `e16` and `e32`,
    /// key 1 for the rest. Hand trace:
    ///
    /// * `mid = 16`, count 32 <= 40: `med3(0, 16, 32)` swaps 16<->0 (e16 to
    ///   the front) then 32<->16 (e32 to the middle, e0 to the back).
    /// * pivot run `[16, 17)`: neither neighbour ties with key 0.
    /// * the right scan passes every key-1 element (`pred(pivot, x)`), so
    ///   `gfirst == last`; the left scan breaks at once on key 1.
    /// * "no room at top" fifteen times: each step moves the pivot one down,
    ///   swapping it with the key-1 element below, until `pfirst = 1`; then the
    ///   left scan meets e16 (a tie), `--pfirst == 0 == glast - 1`, no swap, and
    ///   the partition returns `(0, 2)`: `[e16, e32, e1..e15, e17..e31, e0]`.
    /// * the right part `[2, 33)` is 31 elements of key 1: insertion sort,
    ///   unchanged.
    ///
    /// A stable sort gives `e16, e32, e0, e1, ...`: e0 would lead the key-1 run.
    #[test]
    fn quicksort_partition_reorders_ties_above_thirty_two() {
        let input: Vec<(i32, usize)> = (0..33)
            .map(|i| (if i == 16 || i == 32 { 0 } else { 1 }, i))
            .collect();
        let mut v = input.clone();
        msvc_sort_by(&mut v, |l, r| l.0 < r.0);
        let want: Vec<usize> = [16, 32]
            .into_iter()
            .chain(1..16)
            .chain(17..32)
            .chain(std::iter::once(0))
            .collect();
        assert_eq!(v.iter().map(|p| p.1).collect::<Vec<_>>(), want);
        assert_eq!(reference_sort(&input, 33), want);
    }

    /// With `_Ideal` exhausted, `_Sort_unchecked` takes the heapsort fallback
    /// for any range above 32 elements. Forced here with `_Ideal = 0` on 40
    /// tied-heavy elements: the index replay must agree with the element-move
    /// reference, and be sorted.
    #[test]
    fn exhausted_divisions_fall_back_to_heap_sort() {
        let input: Vec<(i32, usize)> = (0..40).map(|i| ((i * 7 % 5) as i32, i)).collect();
        let mut idx: Vec<usize> = (0..40).collect();
        let mut pred = |a: usize, b: usize| input[a].0 < input[b].0;
        sort_unchecked(&mut idx, 0, 40, 0, &mut pred);
        assert!(idx.windows(2).all(|w| input[w[0]].0 <= input[w[1]].0));
        assert_eq!(idx, reference_sort(&input, 0));
        // And it is the heap path, not insertion sort: the tie order differs
        // from the stable one.
        let mut stable: Vec<usize> = (0..40).collect();
        stable.sort_by_key(|&i| input[i].0);
        assert_ne!(idx, stable);
    }

    /// `_ISORT_MAX` is 32 and `_Insertion_sort_unchecked` is stable, so MSVC's
    /// `std::sort` *is* a stable sort for any range of 32 elements or fewer: it
    /// never reaches the partitioning that reorders ties.
    ///
    /// This is the fact that decides where [`msvc_sort_by`] is worth using. A
    /// site whose vector never exceeds 32 entries cannot tell `msvc_sort_by` and
    /// Rust's `sort_by` apart however often its comparator ties, so switching it
    /// is insurance against larger inputs, not a behaviour change; a site that
    /// does exceed 32 can differ on the very first tie.
    ///
    /// Checked here on an input that is all ties but for a 5-way key, at every
    /// length up to 32 - and then falsified at 33, where the two orders part.
    #[test]
    fn msvc_sort_is_stable_up_to_isort_max_and_not_beyond() {
        assert_eq!(ISORT_MAX, 32);
        for n in 0..=ISORT_MAX {
            let input: Vec<(i32, usize)> = (0..n).map(|i| ((i % 5) as i32, i)).collect();
            let mut mine = input.clone();
            msvc_sort_by(&mut mine, |l, r| l.0 < r.0);
            let mut stable = input.clone();
            stable.sort_by_key(|e| e.0);
            assert_eq!(mine, stable, "n = {n} must come out in stable order");
        }

        // 33 is one past the threshold: the median-of-three partition runs, and
        // the tie order is no longer the stable one. If this ever stops being
        // true, every "the vector is small, so the sort kind cannot matter"
        // argument in the fill and support modules needs re-checking.
        let n = ISORT_MAX + 1;
        let input: Vec<(i32, usize)> = (0..n).map(|i| ((i % 5) as i32, i)).collect();
        let mut mine = input.clone();
        msvc_sort_by(&mut mine, |l, r| l.0 < r.0);
        let mut stable = input.clone();
        stable.sort_by_key(|e| e.0);
        assert!(mine.windows(2).all(|w| w[0].0 <= w[1].0), "still sorted by key");
        assert_ne!(mine, stable, "n = {n} must take the partitioning path");
    }

    /// An independent transcription of the same algorithm over the elements
    /// themselves (`Option` holes, real moves), used to check the index replay.
    fn reference_sort(input: &[(i32, usize)], ideal: isize) -> Vec<usize> {
        let mut a: Vec<(i32, usize)> = input.to_vec();
        let n = a.len();
        ref_sort_unchecked(&mut a, 0, n, ideal);
        a.iter().map(|p| p.1).collect()
    }

    fn lt(x: &(i32, usize), y: &(i32, usize)) -> bool {
        x.0 < y.0
    }

    fn ref_sort_unchecked(a: &mut Vec<(i32, usize)>, mut first: usize, mut last: usize, mut ideal: isize) {
        loop {
            if last - first <= ISORT_MAX {
                for mid in first + 1..last {
                    let val = a[mid];
                    if lt(&val, &a[first]) {
                        a[first..=mid].rotate_right(1);
                        a[first] = val;
                    } else {
                        let mut hole = mid;
                        while lt(&val, &a[hole - 1]) {
                            a[hole] = a[hole - 1];
                            hole -= 1;
                        }
                        a[hole] = val;
                    }
                }
                return;
            }
            if ideal <= 0 {
                let mut v = a[first..last].to_vec();
                // heap on elements
                let bottom = v.len();
                let mut hole = bottom >> 1;
                while hole > 0 {
                    hole -= 1;
                    let val = v[hole];
                    ref_pop_hole(&mut v, hole, bottom, val);
                }
                let mut l = bottom;
                while l >= 2 {
                    let val = v[l - 1];
                    v[l - 1] = v[0];
                    ref_pop_hole(&mut v, 0, l - 1, val);
                    l -= 1;
                }
                a[first..last].copy_from_slice(&v);
                return;
            }
            let mid = ref_partition(a, first, last);
            ideal = (ideal >> 1) + (ideal >> 2);
            if mid.0 - first < last - mid.1 {
                ref_sort_unchecked(a, first, mid.0, ideal);
                first = mid.1;
            } else {
                ref_sort_unchecked(a, mid.1, last, ideal);
                last = mid.0;
            }
        }
    }

    fn ref_pop_hole(v: &mut [(i32, usize)], hole0: usize, bottom: usize, val: (i32, usize)) {
        let top = hole0;
        let mut hole = hole0;
        let mut idx = hole0;
        let mns = (bottom - 1) >> 1;
        while idx < mns {
            idx = 2 * idx + 2;
            if lt(&v[idx], &v[idx - 1]) {
                idx -= 1;
            }
            v[hole] = v[idx];
            hole = idx;
        }
        if idx == mns && bottom % 2 == 0 {
            v[hole] = v[bottom - 1];
            hole = bottom - 1;
        }
        while top < hole {
            let p = (hole - 1) >> 1;
            if !lt(&v[p], &val) {
                break;
            }
            v[hole] = v[p];
            hole = p;
        }
        v[hole] = val;
    }

    fn ref_med3(a: &mut [(i32, usize)], f: usize, m: usize, l: usize) {
        if lt(&a[m], &a[f]) {
            a.swap(m, f);
        }
        if lt(&a[l], &a[m]) {
            a.swap(l, m);
            if lt(&a[m], &a[f]) {
                a.swap(m, f);
            }
        }
    }

    fn ref_partition(a: &mut [(i32, usize)], first: usize, last: usize) -> (usize, usize) {
        let mid = first + ((last - first) >> 1);
        let l = last - 1;
        let count = l - first;
        if 40 < count {
            let step = (count + 1) >> 3;
            let two = step << 1;
            ref_med3(a, first, first + step, first + two);
            ref_med3(a, mid - step, mid, mid + step);
            ref_med3(a, l - two, l - step, l);
            ref_med3(a, first + step, mid, l - step);
        } else {
            ref_med3(a, first, mid, l);
        }
        let (mut pf, mut pl) = (mid, mid + 1);
        while first < pf && !lt(&a[pf - 1], &a[pf]) && !lt(&a[pf], &a[pf - 1]) {
            pf -= 1;
        }
        while pl < last && !lt(&a[pl], &a[pf]) && !lt(&a[pf], &a[pl]) {
            pl += 1;
        }
        let (mut gf, mut gl) = (pl, pf);
        loop {
            while gf < last {
                if lt(&a[pf], &a[gf]) {
                } else if lt(&a[gf], &a[pf]) {
                    break;
                } else {
                    if pl != gf {
                        a.swap(pl, gf);
                    }
                    pl += 1;
                }
                gf += 1;
            }
            while first < gl {
                if lt(&a[gl - 1], &a[pf]) {
                } else if lt(&a[pf], &a[gl - 1]) {
                    break;
                } else {
                    pf -= 1;
                    if pf != gl - 1 {
                        a.swap(pf, gl - 1);
                    }
                }
                gl -= 1;
            }
            if gl == first && gf == last {
                return (pf, pl);
            }
            if gl == first {
                if pl != gf {
                    a.swap(pf, pl);
                }
                pl += 1;
                a.swap(pf, gf);
                pf += 1;
                gf += 1;
            } else if gf == last {
                gl -= 1;
                pf -= 1;
                if gl != pf {
                    a.swap(gl, pf);
                }
                pl -= 1;
                a.swap(pf, pl);
            } else {
                gl -= 1;
                a.swap(gf, gl);
                gf += 1;
            }
        }
    }
}

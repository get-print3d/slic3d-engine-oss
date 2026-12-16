//! Arena-backed intrusive doubly linked list.
//!
//! Not an upstream file. Upstream `libslic3r/Arachne/utils/HalfEdgeGraph.hpp`
//! (OrcaSlicer v2.3.2) stores the skeletal graph as
//! `std::list<node_t> nodes; std::list<edge_t> edges;` and hands out raw
//! `node_t*` / `edge_t*` pointers which stay valid across `emplace_front`,
//! `emplace_back` and `erase`. Rust has no equivalent, so this crate stores the
//! graph in an arena and refers to elements by index (see `arachne::graph`).
//!
//! Two upstream properties have to survive the change, and this type provides
//! both:
//!
//! * **Stable identity.** `erase` only unlinks a slot from the list order; the
//!   value stays readable and the slot is never reused. That matters because
//!   `SkeletalTrapezoidationGraph::collapseSmallEdges` erases nodes from
//!   `graph.nodes` while other edges still point at them, and then keeps
//!   reading `node->p` through those pointers. Upstream that is a read of freed
//!   memory; here it deterministically reads the value the node had when it was
//!   unlinked, which is the benign reading of the same code.
//! * **Insertion order.** `SkeletalTrapezoidation` iterates the edge and node
//!   lists many times and the algorithm is order sensitive; upstream uses
//!   `emplace_front` in `makeNode`/`makeRib`/`transferEdge` and `emplace_back`
//!   in `insertRib`/`insertNode`/`separatePointyQuadEndNodes`, so the visiting
//!   order is *not* the allocation order. The list links below reproduce the
//!   `std::list` order exactly, including the fact that elements appended with
//!   `push_back` during a forward traversal are still visited by that
//!   traversal (`std::list` iterators are not invalidated by insertion).

/// Index of a slot in a [`ListArena`]. Dead slots keep their index forever.
pub type ArenaIdx = u32;

#[derive(Debug)]
struct Slot<T> {
    value: T,
    /// Whether the slot is still part of the list order. An unlinked slot keeps
    /// its value; see the module docs.
    linked: bool,
    prev: Option<ArenaIdx>,
    next: Option<ArenaIdx>,
}

/// An intrusively linked list whose elements live in a `Vec` and are addressed
/// by a stable index.
#[derive(Debug)]
pub struct ListArena<T> {
    slots: Vec<Slot<T>>,
    head: Option<ArenaIdx>,
    tail: Option<ArenaIdx>,
    len: usize,
}

impl<T> Default for ListArena<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> ListArena<T> {
    pub fn new() -> Self {
        ListArena {
            slots: Vec::new(),
            head: None,
            tail: None,
            len: 0,
        }
    }

    /// Number of live elements (`std::list::size`).
    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Number of allocated slots, live or dead. Used to pre-size hash maps.
    #[inline]
    pub fn capacity_used(&self) -> usize {
        self.slots.len()
    }

    /// `std::list::emplace_front`.
    pub fn push_front(&mut self, value: T) -> ArenaIdx {
        let idx = self.slots.len() as ArenaIdx;
        self.slots.push(Slot {
            value,
            linked: true,
            prev: None,
            next: self.head,
        });
        if let Some(h) = self.head {
            self.slots[h as usize].prev = Some(idx);
        } else {
            self.tail = Some(idx);
        }
        self.head = Some(idx);
        self.len += 1;
        idx
    }

    /// `std::list::emplace_back`.
    pub fn push_back(&mut self, value: T) -> ArenaIdx {
        let idx = self.slots.len() as ArenaIdx;
        self.slots.push(Slot {
            value,
            linked: true,
            prev: self.tail,
            next: None,
        });
        if let Some(t) = self.tail {
            self.slots[t as usize].next = Some(idx);
        } else {
            self.head = Some(idx);
        }
        self.tail = Some(idx);
        self.len += 1;
        idx
    }

    /// `std::list::erase`: unlinks the slot from the list order and returns the
    /// id that followed it, mirroring the iterator that `erase` returns
    /// upstream. The value stays readable through [`ListArena::get`]; see the
    /// module docs for why.
    pub fn erase(&mut self, idx: ArenaIdx) -> Option<ArenaIdx> {
        let (prev, next, linked) = {
            let slot = &self.slots[idx as usize];
            (slot.prev, slot.next, slot.linked)
        };
        if !linked {
            return next;
        }
        match prev {
            Some(p) => self.slots[p as usize].next = next,
            None => self.head = next,
        }
        match next {
            Some(n) => self.slots[n as usize].prev = prev,
            None => self.tail = prev,
        }
        let slot = &mut self.slots[idx as usize];
        slot.linked = false;
        slot.prev = None;
        slot.next = None;
        self.len -= 1;
        next
    }

    /// Whether the slot is still part of the list order.
    #[inline]
    pub fn is_linked(&self, idx: ArenaIdx) -> bool {
        self.slots.get(idx as usize).map(|s| s.linked).unwrap_or(false)
    }

    #[inline]
    pub fn get(&self, idx: ArenaIdx) -> &T {
        &self.slots[idx as usize].value
    }

    #[inline]
    pub fn get_mut(&mut self, idx: ArenaIdx) -> &mut T {
        &mut self.slots[idx as usize].value
    }

    /// First element in list order (`begin()`), or `None` when empty.
    #[inline]
    pub fn head(&self) -> Option<ArenaIdx> {
        self.head
    }

    /// Successor in list order. Reading it fresh on every step is what makes a
    /// traversal see elements appended during the traversal.
    #[inline]
    pub fn next_of(&self, idx: ArenaIdx) -> Option<ArenaIdx> {
        self.slots[idx as usize].next
    }

    /// Snapshot of the live ids in list order. Use when the traversal must not
    /// observe its own insertions.
    pub fn ids(&self) -> Vec<ArenaIdx> {
        let mut out = Vec::with_capacity(self.len);
        let mut cur = self.head;
        while let Some(idx) = cur {
            out.push(idx);
            cur = self.slots[idx as usize].next;
        }
        out
    }

    /// Iterate live elements in list order.
    pub fn iter(&self) -> impl Iterator<Item = (ArenaIdx, &T)> {
        let mut cur = self.head;
        std::iter::from_fn(move || {
            let idx = cur?;
            let slot = &self.slots[idx as usize];
            cur = slot.next;
            Some((idx, &slot.value))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn front_and_back_insertion_order_matches_std_list() {
        let mut l = ListArena::new();
        let b = l.push_back(1);
        let a = l.push_front(0);
        let c = l.push_back(2);
        assert_eq!(l.ids(), vec![a, b, c]);
        assert_eq!(l.iter().map(|(_, v)| *v).collect::<Vec<_>>(), vec![0, 1, 2]);
    }

    #[test]
    fn erase_unlinks_but_keeps_the_value_readable() {
        let mut l = ListArena::new();
        let a = l.push_back('a');
        let b = l.push_back('b');
        let c = l.push_back('c');
        assert_eq!(l.erase(b), Some(c));
        assert_eq!(l.ids(), vec![a, c]);
        assert_eq!(*l.get(a), 'a');
        assert_eq!(*l.get(c), 'c');
        assert!(!l.is_linked(b));
        // collapseSmallEdges still dereferences erased nodes, so the value has
        // to stay readable rather than panic.
        assert_eq!(*l.get(b), 'b');
        assert_eq!(l.len(), 2);
        // Erasing twice is a no-op.
        l.erase(b);
        assert_eq!(l.len(), 2);
    }

    #[test]
    fn traversal_sees_elements_appended_during_traversal() {
        // std::list iterators are not invalidated by insertion, and
        // SkeletalTrapezoidation::applyTransitions relies on that.
        let mut l = ListArena::new();
        l.push_back(0);
        let mut seen = Vec::new();
        let mut cur = l.head();
        while let Some(idx) = cur {
            let v = *l.get(idx);
            seen.push(v);
            if v < 3 {
                let _ = l.push_back(v + 1);
            }
            cur = l.next_of(idx);
        }
        assert_eq!(seen, vec![0, 1, 2, 3]);
    }
}

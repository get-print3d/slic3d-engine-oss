//! Port of `PolyNode` / `PolyTree` from deps_src/clipper/clipper.{hpp,cpp}
//! (OrcaSlicer v2.3.2).
//!
//! Upstream keeps all nodes in a flat `AllNodes` vector and links them with raw
//! `Childs`/`Parent` pointers; `IsHole()` is computed from the depth of the node.
//! Here the tree owns its children directly and the hole flag is stored per node
//! (recomputed from the depth whenever the tree structure changes), which yields
//! exactly the same `is_hole()`/`is_open()` answers for every node.

use std::ops::{Deref, DerefMut};

use crate::int_point::ClipperPoint;

/// `ClipperLib::PolyNode`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PolyNode<P> {
    pub contour: Vec<P>,
    pub childs: Vec<PolyNode<P>>,
    pub(crate) is_open: bool,
    pub(crate) is_hole: bool,
}

impl<P: ClipperPoint> PolyNode<P> {
    pub(crate) fn new() -> Self {
        Self {
            contour: Vec::new(),
            childs: Vec::new(),
            is_open: false,
            is_hole: false,
        }
    }

    /// `PolyNode::IsHole()`: a node delimits a hole if it has an odd number of
    /// parent loops (the tree root itself does not count).
    #[inline]
    pub fn is_hole(&self) -> bool {
        self.is_hole
    }

    /// `PolyNode::IsOpen()`.
    #[inline]
    pub fn is_open(&self) -> bool {
        self.is_open
    }

    /// `PolyNode::ChildCount()`.
    #[inline]
    pub fn child_count(&self) -> usize {
        self.childs.len()
    }

    /// `PolyNode::AddChild()`: append a child; its hole state is derived from ours.
    /// (The clipper builds its tree through [`PolyTree::from_flat`] instead.)
    #[allow(dead_code)]
    pub(crate) fn add_child(&mut self, mut child: PolyNode<P>) {
        child.set_depth_parity(!self.is_hole);
        self.childs.push(child);
    }

    /// Re-derive the hole flags of this node and all its descendants from the
    /// nesting depth, `is_hole` being the state this node should have.
    pub(crate) fn set_depth_parity(&mut self, is_hole: bool) {
        self.is_hole = is_hole;
        for child in &mut self.childs {
            child.set_depth_parity(!is_hole);
        }
    }

    /// Number of nodes in this subtree, excluding `self`.
    fn count_descendants(&self) -> usize {
        self.childs.iter().map(|c| 1 + c.count_descendants()).sum()
    }

    /// Depth-first traversal over this node and all its descendants (`GetNext()`
    /// upstream, expressed as an iterator).
    pub fn iter_depth_first(&self) -> impl Iterator<Item = &PolyNode<P>> {
        let mut stack: Vec<&PolyNode<P>> = vec![self];
        std::iter::from_fn(move || {
            let node = stack.pop()?;
            for child in node.childs.iter().rev() {
                stack.push(child);
            }
            Some(node)
        })
    }
}

/// `ClipperLib::PolyTree`. The tree is itself the root `PolyNode` (empty contour),
/// so it dereferences to [`PolyNode`] for `childs`, `child_count()` etc.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PolyTree<P> {
    root: PolyNode<P>,
}

impl<P: ClipperPoint> PolyTree<P> {
    pub fn new() -> Self {
        Self {
            root: PolyNode::new(),
        }
    }

    /// `PolyTree::GetFirst()`: the first top-level node, if any.
    #[inline]
    pub fn get_first(&self) -> Option<&PolyNode<P>> {
        self.root.childs.first()
    }

    /// `PolyTree::Clear()`.
    pub fn clear(&mut self) {
        self.root.childs.clear();
    }

    /// Consume the tree, yielding its root node (empty contour, top-level nodes as
    /// `childs`). Used by the moving `PolyTreeToPaths(PolyTree&&)` overload.
    pub fn into_root(self) -> PolyNode<P> {
        self.root
    }

    /// `PolyTree::Total()`: the number of nodes in the tree. Upstream returns the
    /// size of `AllNodes` minus one when the outermost node was hidden by
    /// `RemoveOutermostPolygon()`; this port counts the reachable nodes, which is
    /// the same number in that case and is only used to pre-size vectors.
    pub fn total(&self) -> usize {
        self.root.count_descendants()
    }

    /// Iterate over every node in the tree, depth first, excluding the root.
    pub fn iter_depth_first(&self) -> impl Iterator<Item = &PolyNode<P>> {
        self.root.iter_depth_first().skip(1)
    }

    /// `PolyTree::RemoveOutermostPolygon()` (a PrusaSlicer addition used by the
    /// negative-offset path of `ClipperOffset::Execute(PolyTree&, ...)`): if the
    /// tree has exactly one top-level node with children, that node is dropped
    /// and its children become the top-level nodes; otherwise the tree is cleared.
    pub fn remove_outermost_polygon(&mut self) {
        if self.root.child_count() == 1 && self.root.childs[0].child_count() > 0 {
            let outer = self.root.childs.pop().expect("one child");
            self.root.childs = outer.childs;
            for child in &mut self.root.childs {
                child.set_depth_parity(false);
            }
        } else {
            self.clear();
        }
    }

    /// Build a tree from a flat node list with parent links (`None` = root),
    /// preserving the order in which children were attached.
    pub(crate) fn from_flat(nodes: Vec<PolyNode<P>>, parents: Vec<Option<usize>>) -> Self {
        let n = nodes.len();
        let mut child_lists: Vec<Vec<usize>> = vec![Vec::new(); n];
        let mut root_children: Vec<usize> = Vec::new();
        for (i, parent) in parents.iter().enumerate() {
            match parent {
                Some(p) => child_lists[*p].push(i),
                None => root_children.push(i),
            }
        }
        let mut slots: Vec<Option<PolyNode<P>>> = nodes.into_iter().map(Some).collect();
        fn build<P: ClipperPoint>(
            i: usize,
            is_hole: bool,
            slots: &mut [Option<PolyNode<P>>],
            child_lists: &[Vec<usize>],
        ) -> PolyNode<P> {
            let mut node = slots[i].take().expect("node used once");
            node.is_hole = is_hole;
            let children = &child_lists[i];
            node.childs.reserve(children.len());
            for &c in children {
                let child = build(c, !is_hole, slots, child_lists);
                node.childs.push(child);
            }
            node
        }
        let mut tree = PolyTree::new();
        tree.root.childs.reserve(root_children.len());
        for c in root_children {
            let child = build(c, false, &mut slots, &child_lists);
            tree.root.childs.push(child);
        }
        tree
    }
}

impl<P> Deref for PolyTree<P> {
    type Target = PolyNode<P>;
    #[inline]
    fn deref(&self) -> &PolyNode<P> {
        &self.root
    }
}

impl<P> DerefMut for PolyTree<P> {
    #[inline]
    fn deref_mut(&mut self) -> &mut PolyNode<P> {
        &mut self.root
    }
}
